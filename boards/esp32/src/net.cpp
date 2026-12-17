#include "net.hpp"

#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <strings.h>

#include "driver/uart.h"
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_http_server.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/stream_buffer.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "mdns.h"
#include "nvs.h"
#include "ping/ping_sock.h"

namespace net {
namespace {
constexpr uart_port_t kUart = UART_NUM_0;
constexpr size_t kInSize = 6144, kOutSize = 4096;
constexpr int kMaxClients = 4;     // WebSocket clients
constexpr size_t kBacklog = 2048;  // output a client may be behind before it is dropped
constexpr const char* kHostname = "motion";
constexpr const char* kNvsSpace = "wifi";
constexpr uint64_t kRetryUs = 3000000;
constexpr uint64_t kRestartAfterUs = 20000000;  // restart WiFi if disconnected this long
// 44 * 0.25 dBm (snaps to 9.5 dBm on ESP32): default 20 dBm stalls DevKit radios under steady traffic.
constexpr int8_t kMaxTxPowerQdbm = 44;

StreamBufferHandle_t in_ = nullptr, out_ = nullptr;
SemaphoreHandle_t in_lock_ = nullptr, out_lock_ = nullptr;

char ssid_[33] = "", password_[65] = "", ip_[16] = "";
std::atomic<bool> connected_{false}, lost_said_{false};
std::atomic<uint64_t> apply_at_{0}, retry_at_{0}, disconnected_at_{0};
esp_netif_t* sta_ = nullptr;
esp_ping_handle_t ping_ = nullptr;
std::atomic<int> ping_misses_{0}, rejoins_{0}, restarts_{0}, failed_rejoins_{0};
std::atomic<bool> restart_wifi_{false}, rejoin_pending_{false};
std::atomic<uint32_t> ws_rx_frames_{0}, ws_rx_bytes_{0}, ws_tx_frames_{0}, ws_tx_bytes_{0};

httpd_handle_t http_ = nullptr;

struct Client {
    int fd = -1;
    size_t used = 0;
    char backlog[kBacklog];
};
Client clients_[kMaxClients];
SemaphoreHandle_t clients_lock_ = nullptr;

uint64_t now_us() { return static_cast<uint64_t>(esp_timer_get_time()); }

void say(const char* text) { write(text, strlen(text)); }

// Escape a short string for JSON (only quotes and backslashes).
void json_str(const char* src, char* dst, size_t size) {
    size_t j = 0;
    for (size_t i = 0; src[i] && j + 2 < size; ++i) {
        if (src[i] == '"' || src[i] == '\\') dst[j++] = '\\';
        dst[j++] = src[i];
    }
    dst[j] = 0;
}

void wifi_status_json(char* out, size_t size) {
    wifi_ap_record_t ap = {};
    const bool joined = esp_wifi_sta_get_ap_info(&ap) == ESP_OK && connected_.load();
    int ws = 0;
    for (const Client& c : clients_) ws += c.fd >= 0;
    int8_t tx_qdbm = 0;
    esp_wifi_get_max_tx_power(&tx_qdbm);
    char esc_ssid[68];
    json_str(ssid_, esc_ssid, sizeof esc_ssid);
    snprintf(out, size,
             "{\"type\":\"wifi\",\"joined\":%s,\"ssid\":\"%s\",\"ip\":\"%s\",\"host\":\"%s.local\","
             "\"rssi\":%d,\"channel\":%d,\"bw\":%d,\"tx_dbm\":%.1f,"
             "\"heap\":%lu,\"least_heap\":%lu,\"biggest_block\":%lu,"
             "\"ws_clients\":%d,\"ping_misses\":%d,\"rejoins\":%d,\"restarts\":%d}",
             joined ? "true" : "false", esc_ssid, joined ? ip_ : "", kHostname,
             joined ? ap.rssi : 0, joined ? ap.primary : 0, joined ? (ap.second ? 40 : 20) : 0,
             tx_qdbm * 0.25, static_cast<unsigned long>(esp_get_free_heap_size()),
             static_cast<unsigned long>(esp_get_minimum_free_heap_size()),
             static_cast<unsigned long>(heap_caps_get_largest_free_block(MALLOC_CAP_8BIT)), ws,
             ping_misses_.load(), rejoins_.load(), restarts_.load());
}

// ---- Input: every channel into one stream, for the controller on core 1 ----

size_t input_room() { return xStreamBufferSpacesAvailable(in_); }

void push_input(const char* data, size_t length) {
    xSemaphoreTake(in_lock_, portMAX_DELAY);
    xStreamBufferSend(in_, data, length, 0);
    xSemaphoreGive(in_lock_);
}

// ---- WiFi credentials, in NVS ----

void load_credentials() {
    nvs_handle_t h;
    if (nvs_open(kNvsSpace, NVS_READONLY, &h) != ESP_OK) return;
    size_t size = sizeof ssid_;
    if (nvs_get_str(h, "ssid", ssid_, &size) != ESP_OK) ssid_[0] = 0;
    size = sizeof password_;
    if (nvs_get_str(h, "password", password_, &size) != ESP_OK) password_[0] = 0;
    nvs_close(h);
}

bool save_credential(const char* key, const char* value) {
    nvs_handle_t h;
    if (nvs_open(kNvsSpace, NVS_READWRITE, &h) != ESP_OK) return false;
    const bool ok = nvs_set_str(h, key, value) == ESP_OK && nvs_commit(h) == ESP_OK;
    nvs_close(h);
    return ok;
}

void join() {
    if (!ssid_[0]) return;
    wifi_config_t config = {};
    memcpy(config.sta.ssid, ssid_, strlen(ssid_));
    memcpy(config.sta.password, password_, strlen(password_));
    // Scan every channel and pick the strongest AP (important on multi-node meshes).
    config.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
    config.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
    esp_wifi_set_config(WIFI_IF_STA, &config);
    if (esp_wifi_connect() != ESP_OK) retry_at_ = now_us() + kRetryUs;
}

void on_ping_answer(esp_ping_handle_t, void*) {
    ping_misses_ = 0;
    failed_rejoins_ = 0;
}

void on_ping_miss(esp_ping_handle_t, void*) {
    if (!connected_) return;
    if (++ping_misses_ % 3) return;
    if (++failed_rejoins_ % 4 == 0) {
        say("{\"type\":\"wifi_event\",\"event\":\"restart\"}\n");
        ++restarts_;
        restart_wifi_ = true;
        return;
    }
    say("{\"type\":\"wifi_event\",\"event\":\"rejoin\"}\n");
    ++rejoins_;
    apply_at_ = now_us();
}

void watch_router(uint32_t gateway) {
    if (ping_) {
        esp_ping_stop(ping_);
        esp_ping_delete_session(ping_);
        ping_ = nullptr;
    }
    ping_misses_ = 0;
    esp_ping_config_t config = ESP_PING_DEFAULT_CONFIG();
    config.count = ESP_PING_COUNT_INFINITE;
    config.interval_ms = 2000;
    config.data_size = 8;
    config.target_addr.type = IPADDR_TYPE_V4;
    config.target_addr.u_addr.ip4.addr = gateway;
    esp_ping_callbacks_t callbacks = {};
    callbacks.on_ping_success = on_ping_answer;
    callbacks.on_ping_timeout = on_ping_miss;
    if (esp_ping_new_session(&config, &callbacks, &ping_) == ESP_OK) esp_ping_start(ping_);
}

void on_event(void*, esp_event_base_t base, int32_t id, void* data) {
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        join();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        const auto* event = static_cast<const wifi_event_sta_disconnected_t*>(data);
        if (!disconnected_at_) disconnected_at_ = now_us();
        if (event->reason == WIFI_REASON_ASSOC_LEAVE) {
            connected_ = false;
            if (rejoin_pending_.exchange(false) && ssid_[0]) retry_at_ = now_us();
            return;
        }
        if (connected_.exchange(false) || !lost_said_.exchange(true)) {
            char text[128];
            snprintf(text, sizeof text, "{\"type\":\"wifi_event\",\"event\":\"disconnected\",\"reason\":%d}\n",
                     event->reason);
            say(text);
        }
        if (ssid_[0]) retry_at_ = now_us() + kRetryUs;
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const auto* event = static_cast<const ip_event_got_ip_t*>(data);
        snprintf(ip_, sizeof ip_, IPSTR, IP2STR(&event->ip_info.ip));
        connected_ = true;
        lost_said_ = false;
        retry_at_ = 0;
        disconnected_at_ = 0;
        watch_router(event->ip_info.gw.addr);
        char esc_ssid[68], text[192];
        json_str(ssid_, esc_ssid, sizeof esc_ssid);
        snprintf(text, sizeof text,
                 "{\"type\":\"wifi_event\",\"event\":\"joined\",\"ssid\":\"%s\",\"ip\":\"%s\",\"ws\":\"ws://%s/ws\"}\n",
                 esc_ssid, ip_, ip_);
        say(text);
    }
}

void start_wifi() {
    esp_netif_init();
    esp_event_loop_create_default();
    sta_ = esp_netif_create_default_wifi_sta();
    esp_netif_set_hostname(sta_, kHostname);
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    esp_wifi_init(&init);
    esp_wifi_set_storage(WIFI_STORAGE_RAM);
    esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_event, nullptr, nullptr);
    esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_event, nullptr, nullptr);
    esp_wifi_set_mode(WIFI_MODE_STA);
    esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT20);
    esp_wifi_start();
    esp_wifi_set_ps(WIFI_PS_NONE);
    esp_wifi_set_max_tx_power(kMaxTxPowerQdbm);
    if (mdns_init() == ESP_OK) {
        mdns_hostname_set(kHostname);
        mdns_instance_name_set("motion controller");
        mdns_service_add(nullptr, "_http", "_tcp", 80, nullptr, 0);
    }
}

// ---- WebSocket: ws://<board>/ws ----

bool client_add(int fd) {
    for (Client& c : clients_) {
        if (c.fd < 0) {
            c.fd = fd;
            c.used = 0;
            return true;
        }
    }
    return false;
}

void client_drop(Client& c) {
    httpd_sess_trigger_close(http_, c.fd);
    c.fd = -1;
}

esp_err_t on_ws_open(httpd_req_t* req) {
    const int fd = httpd_req_to_sockfd(req);
    int on = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &on, sizeof on);
    xSemaphoreTake(clients_lock_, portMAX_DELAY);
    const bool added = client_add(fd);
    xSemaphoreGive(clients_lock_);
    return added ? ESP_OK : ESP_FAIL;
}

esp_err_t on_ws(httpd_req_t* req) {
    if (req->method == HTTP_GET) return ESP_OK;
    static uint8_t payload[4096];
    httpd_ws_frame_t frame = {};
    if (httpd_ws_recv_frame(req, &frame, 0) != ESP_OK) return ESP_FAIL;
    if (frame.len > sizeof payload) return ESP_FAIL;
    if (!frame.len) return ESP_OK;
    frame.payload = payload;
    if (httpd_ws_recv_frame(req, &frame, frame.len) != ESP_OK) return ESP_FAIL;
    if (frame.type != HTTPD_WS_TYPE_TEXT && frame.type != HTTPD_WS_TYPE_BINARY) return ESP_OK;
    ++ws_rx_frames_;
    ws_rx_bytes_ += static_cast<uint32_t>(frame.len);
    for (int waited = 0; input_room() < frame.len; ++waited) {
        if (waited > 2000) return ESP_FAIL;
        vTaskDelay(1);
    }
    push_input(reinterpret_cast<const char*>(payload), frame.len);
    return ESP_OK;
}

esp_err_t on_root(httpd_req_t* req) {
    char text[256];
    snprintf(text, sizeof text,
             "motion controller (%s, protocol motion/1)\nWebSocket: ws://%s/ws (JSON control/telemetry + C1 binary streaming).\n",
             kHostname, ip_[0] ? ip_ : "motion.local");
    httpd_resp_set_type(req, "text/plain");
    return httpd_resp_sendstr(req, text);
}

void on_close(httpd_handle_t, int fd) {
    xSemaphoreTake(clients_lock_, portMAX_DELAY);
    for (Client& c : clients_) {
        if (c.fd == fd) c.fd = -1;
    }
    close(fd);
    xSemaphoreGive(clients_lock_);
}

void start_http() {
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.core_id = 0;
    config.max_open_sockets = 4;
    config.lru_purge_enable = true;
    config.close_fn = on_close;
    if (httpd_start(&http_, &config) != ESP_OK) return;
    httpd_uri_t ws = {};
    ws.uri = "/ws";
    ws.method = HTTP_GET;
    ws.handler = on_ws;
    ws.is_websocket = true;
    ws.ws_post_handshake_cb = on_ws_open;
    httpd_register_uri_handler(http_, &ws);
    httpd_uri_t root = {};
    root.uri = "/";
    root.method = HTTP_GET;
    root.handler = on_root;
    httpd_register_uri_handler(http_, &root);
}

void clients_send(const char* data, size_t length) {
    xSemaphoreTake(clients_lock_, portMAX_DELAY);
    for (Client& c : clients_) {
        if (c.fd < 0) continue;
        if (httpd_ws_get_fd_info(http_, c.fd) != HTTPD_WS_CLIENT_WEBSOCKET) {
            c.fd = -1;
            continue;
        }
        if (length) {
            const size_t head = length < 126 ? 2 : 4;
            if (c.used + head + length > kBacklog) {
                client_drop(c);
                continue;
            }
            char* at = c.backlog + c.used;
            at[0] = static_cast<char>(0x81);  // final, text
            if (head == 2) {
                at[1] = static_cast<char>(length);
            } else {
                at[1] = 126;
                at[2] = static_cast<char>(length >> 8);
                at[3] = static_cast<char>(length & 0xFF);
            }
            memcpy(at + head, data, length);
            c.used += head + length;
            ++ws_tx_frames_;
            ws_tx_bytes_ += static_cast<uint32_t>(head + length);
        }
        if (!c.used) continue;
        const int n = send(c.fd, c.backlog, c.used, MSG_DONTWAIT);
        if (n > 0) {
            memmove(c.backlog, c.backlog + n, c.used - static_cast<size_t>(n));
            c.used -= static_cast<size_t>(n);
        } else if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
            client_drop(c);
        }
    }
    xSemaphoreGive(clients_lock_);
}

// ---- The I/O task, core 0 ----

void io_task(void*) {
    uart_driver_install(kUart, 1024, 2048, 0, nullptr, 0);
    load_credentials();
    start_wifi();
    start_http();
    static char buffer[1024];
    while (true) {
        if (input_room() >= 256) {
            const int n = uart_read_bytes(kUart, buffer, 256, 0);
            if (n > 0) push_input(buffer, static_cast<size_t>(n));
        }
        size_t n = xStreamBufferReceive(out_, buffer, sizeof buffer, 1);
        if (n) uart_write_bytes(kUart, buffer, n);
        clients_send(buffer, n);
        while (!xStreamBufferIsEmpty(out_) && (n = xStreamBufferReceive(out_, buffer, sizeof buffer, 0)) > 0) {
            uart_write_bytes(kUart, buffer, n);
            clients_send(buffer, n);
        }
        if (restart_wifi_.exchange(false)) {
            apply_at_ = retry_at_ = 0;
            rejoin_pending_ = false;
            disconnected_at_ = now_us();
            esp_wifi_stop();
            esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT20);
            esp_wifi_start();
            esp_wifi_set_ps(WIFI_PS_NONE);
            esp_wifi_set_max_tx_power(kMaxTxPowerQdbm);
        }
        const uint64_t disc = disconnected_at_;
        if (disc && !connected_ && ssid_[0] && now_us() - disc >= kRestartAfterUs) {
            say("{\"type\":\"wifi_event\",\"event\":\"restart\"}\n");
            ++restarts_;
            restart_wifi_ = true;
        }
        const uint64_t apply = apply_at_;
        if (apply && now_us() >= apply) {
            apply_at_ = 0;
            retry_at_ = 0;
            wifi_ap_record_t ap = {};
            if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
                rejoin_pending_ = true;
                retry_at_ = now_us() + kRetryUs;
                esp_wifi_disconnect();
            } else {
                join();
            }
        }
        const uint64_t retry = retry_at_;
        if (retry && now_us() >= retry && !connected_) {
            retry_at_ = 0;
            rejoin_pending_ = false;
            join();
        }
    }
}
}  // namespace

void start() {
    in_ = xStreamBufferCreate(kInSize, 1);
    out_ = xStreamBufferCreate(kOutSize, 1);
    in_lock_ = xSemaphoreCreateMutex();
    out_lock_ = xSemaphoreCreateMutex();
    clients_lock_ = xSemaphoreCreateMutex();
    xTaskCreatePinnedToCore(io_task, "io", 6144, nullptr, 4, nullptr, 0);
}

size_t read(char* out, size_t max) { return xStreamBufferReceive(in_, out, max, 0); }

void write(const char* text, size_t length) {
    xSemaphoreTake(out_lock_, portMAX_DELAY);
    xStreamBufferSend(out_, text, length, pdMS_TO_TICKS(100));
    xSemaphoreGive(out_lock_);
}

bool wifi_cmd(const char* args, char* out, size_t size) {
    if (!args || !args[0] || !strcasecmp(args, "status")) {
        wifi_status_json(out, size);
        return true;
    }
    if (!strncasecmp(args, "ssid ", 5)) {
        const char* val = args + 5;
        if (strlen(val) > 32) {
            snprintf(out, size, "{\"type\":\"error\",\"message\":\"SSID is at most 32 characters\"}");
            return true;
        }
        strcpy(ssid_, val);
        if (!save_credential("ssid", ssid_)) {
            snprintf(out, size, "{\"type\":\"error\",\"message\":\"failed to save SSID\"}");
            return true;
        }
        apply_at_ = now_us() + 200000;
        snprintf(out, size, "{\"type\":\"ok\"}");
        return true;
    }
    if (!strncasecmp(args, "password ", 9)) {
        const char* val = args + 9;
        if (strlen(val) > 64) {
            snprintf(out, size, "{\"type\":\"error\",\"message\":\"password is at most 64 characters\"}");
            return true;
        }
        strcpy(password_, val);
        if (!save_credential("password", password_)) {
            snprintf(out, size, "{\"type\":\"error\",\"message\":\"failed to save password\"}");
            return true;
        }
        apply_at_ = now_us() + 200000;
        snprintf(out, size, "{\"type\":\"ok\"}");
        return true;
    }
    if (!strcasecmp(args, "rejoin")) {
        ++rejoins_;
        apply_at_ = now_us() + 100000;
        snprintf(out, size, "{\"type\":\"ok\"}");
        return true;
    }
    if (!strcasecmp(args, "stats")) {
        snprintf(out, size,
                 "{\"type\":\"wifi_stats\",\"rx_frames\":%lu,\"rx_bytes\":%lu,\"tx_frames\":%lu,\"tx_bytes\":%lu,"
                 "\"heap\":%lu,\"least_heap\":%lu}",
                 (unsigned long)ws_rx_frames_.load(), (unsigned long)ws_rx_bytes_.load(),
                 (unsigned long)ws_tx_frames_.load(), (unsigned long)ws_tx_bytes_.load(),
                 (unsigned long)esp_get_free_heap_size(), (unsigned long)esp_get_minimum_free_heap_size());
        return true;
    }
    if (!strcasecmp(args, "reset")) {
        ws_rx_frames_ = ws_rx_bytes_ = ws_tx_frames_ = ws_tx_bytes_ = 0;
        snprintf(out, size, "{\"type\":\"ok\"}");
        return true;
    }
    snprintf(out, size, "{\"type\":\"error\",\"message\":\"usage: wifi [status|ssid NAME|password PASS|rejoin|stats|reset]\"}");
    return true;
}
}  // namespace net
