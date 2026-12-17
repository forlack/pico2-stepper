#include "net.hpp"

#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <strings.h>

#include "driver/uart.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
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
// Input holds what a counting sender has in flight (4 KB, $I) with room to spare; output is
// replies and reports, drained every millisecond. RAM is short once WiFi runs (about 35 KB
// free), so nothing here is bigger than it needs to be.
constexpr size_t kInSize = 6144, kOutSize = 4096;
constexpr int kTcpPort = 23, kMaxClients = 4;  // WebSocket and TCP together
constexpr size_t kBacklog = 2048;  // output a client may be behind before it is dropped
constexpr const char* kHostname = "motion";
constexpr const char* kNvsSpace = "wifi";
constexpr uint64_t kRetryUs = 3000000;
constexpr uint64_t kRestartAfterUs = 20000000;  // restart WiFi if disconnected this long
// 44 * 0.25 dBm (snaps to 9.5 dBm on ESP32): default 20 dBm stalls DevKit radios under steady traffic.
constexpr int8_t kMaxTxPowerQdbm = 44;

StreamBufferHandle_t in_ = nullptr, out_ = nullptr;
SemaphoreHandle_t in_lock_ = nullptr, out_lock_ = nullptr;  // each buffer has one reader, several writers

// WiFi state. The event handler and the I/O task change it; $I reads it.
char ssid_[33] = "", password_[65] = "", ip_[16] = "";
std::atomic<bool> connected_{false}, lost_said_{false};
// When to join with new credentials (a moment after the last $Sta/..., so a name and a
// password sent together make one try), and when to try again after a failure.
std::atomic<uint64_t> apply_at_{0}, retry_at_{0}, disconnected_at_{0};
esp_netif_t* sta_ = nullptr;
// The link watchdog: the router is pinged every 2 s, and three misses in a row mean the link
// is stuck (seen here: still associated, hearing beacons, but answering nothing, not even
// ARP, until a restart), so the board joins again.
// Every third miss joins again; after three joins that didn't help, the WiFi driver restarts
// (seen: associated again, but no address and no answers).
esp_ping_handle_t ping_ = nullptr;
std::atomic<int> ping_misses_{0}, rejoins_{0}, restarts_{0}, failed_rejoins_{0};
std::atomic<bool> restart_wifi_{false}, rejoin_pending_{false};

httpd_handle_t http_ = nullptr;
int tcp_listen_ = -1;

// WebSocket and TCP clients. The I/O task writes to them itself, never waiting: what a
// stalled WiFi link can't take yet waits in the client's backlog, and only a client
// kBacklog behind is dropped. (ESP-IDF's async WebSocket send allocated twice a frame and
// ran the heap dry under load; blocking sends dropped clients at every WiFi hiccup.) The
// lock keeps a WebSocket from being closed, and its number reused, mid-send.
struct Client {
    int fd = -1;
    bool ws = false;
    size_t used = 0;
    char backlog[kBacklog];
};
Client clients_[kMaxClients];
SemaphoreHandle_t clients_lock_ = nullptr;

uint64_t now_us() { return static_cast<uint64_t>(esp_timer_get_time()); }

// $Net: the network's health in one line.
void health(char* out, size_t size) {
    wifi_ap_record_t ap = {};
    const bool joined = esp_wifi_sta_get_ap_info(&ap) == ESP_OK;
    int ws = 0, tcp = 0;
    for (const Client& c : clients_) (c.ws ? ws : tcp) += c.fd >= 0;
    int8_t tx_qdbm = 0;
    esp_wifi_get_max_tx_power(&tx_qdbm);
    snprintf(out, size,
             "net: %s signal %d dBm channel %d (%d MHz) tx %.1f dBm, heap %lu free (least %lu, biggest block %lu), WebSockets %d, "
             "TCP %d, router pings missed %d, rejoins %d, WiFi restarts %d",
             joined ? "joined," : "not joined,", joined ? ap.rssi : 0, joined ? ap.primary : 0,
             joined ? (ap.second ? 40 : 20) : 0, tx_qdbm * 0.25,
             static_cast<unsigned long>(esp_get_free_heap_size()), static_cast<unsigned long>(esp_get_minimum_free_heap_size()),
             static_cast<unsigned long>(heap_caps_get_largest_free_block(MALLOC_CAP_8BIT)), ws, tcp, ping_misses_.load(),
             rejoins_.load(), restarts_.load());
}

void say(const char* text) { write(text, strlen(text)); }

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
    if (!connected_) return;  // already reconnecting; don't interrupt an in-progress join
    if (++ping_misses_ % 3) return;
    if (++failed_rejoins_ % 4 == 0) {
        say("[MSG:WiFi: still no answer; restarting WiFi]\r\n");
        ++restarts_;
        restart_wifi_ = true;
        return;
    }
    say("[MSG:WiFi: the router stopped answering; joining again]\r\n");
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
        if (event->reason == WIFI_REASON_ASSOC_LEAVE) {  // ours: new credentials or rejoin
            connected_ = false;
            if (rejoin_pending_.exchange(false) && ssid_[0]) retry_at_ = now_us();
            return;
        }
        if (connected_.exchange(false) || !lost_said_.exchange(true)) {
            char text[96];
            snprintf(text, sizeof text, "[MSG:WiFi: can't reach %s (reason %d), trying again]\r\n", ssid_, event->reason);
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
        char text[160];
        snprintf(text, sizeof text, "[MSG:WiFi: joined %s. ws://%s/ws, TCP %s:%d, %s.local]\r\n", ssid_, ip_, ip_,
                 kTcpPort, kHostname);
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
    esp_wifi_set_storage(WIFI_STORAGE_RAM);  // the credentials are ours, in our NVS space
    esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_event, nullptr, nullptr);
    esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_event, nullptr, nullptr);
    esp_wifi_set_mode(WIFI_MODE_STA);
    // 20 MHz only: ESP-IDF defaults to HT40, which overlaps adjacent 2.4 GHz channels and
    // hurts coexistence with 802.11ax APs.
    esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT20);
    esp_wifi_start();
    esp_wifi_set_ps(WIFI_PS_NONE);  // power saving adds up to 100 ms to each reply
    esp_wifi_set_max_tx_power(kMaxTxPowerQdbm);
    if (mdns_init() == ESP_OK) {
        mdns_hostname_set(kHostname);
        mdns_instance_name_set("motion controller");
        mdns_service_add(nullptr, "_http", "_tcp", 80, nullptr, 0);
        mdns_service_add(nullptr, "_telnet", "_tcp", kTcpPort, nullptr, 0);
    }
}

// ---- WebSocket: ws://<board>/ws, the same bytes as the serial line ----

// With clients_lock_ held.
bool client_add(int fd, bool ws) {
    for (Client& c : clients_) {
        if (c.fd < 0) {
            c.fd = fd;
            c.ws = ws;
            c.used = 0;
            return true;
        }
    }
    return false;
}

// With clients_lock_ held.
void client_drop(Client& c) {
    if (c.ws) httpd_sess_trigger_close(http_, c.fd);  // the server closes it (on_close)
    else close(c.fd);
    c.fd = -1;
}

// After the handshake (IDF doesn't call on_ws for it): output goes to it from now on.
esp_err_t on_ws_open(httpd_req_t* req) {
    const int fd = httpd_req_to_sockfd(req);
    int on = 1;  // each ok at once: Nagle and the PC's delayed ACK made them wait 40-70 ms
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &on, sizeof on);
    xSemaphoreTake(clients_lock_, portMAX_DELAY);
    const bool added = client_add(fd, true);
    xSemaphoreGive(clients_lock_);
    return added ? ESP_OK : ESP_FAIL;  // full: the server closes it
}

esp_err_t on_ws(httpd_req_t* req) {
    if (req->method == HTTP_GET) return ESP_OK;
    static uint8_t payload[4096];  // the server has one task
    httpd_ws_frame_t frame = {};
    if (httpd_ws_recv_frame(req, &frame, 0) != ESP_OK) return ESP_FAIL;
    if (frame.len > sizeof payload) return ESP_FAIL;  // more than a sender may have in flight
    if (!frame.len) return ESP_OK;
    frame.payload = payload;
    if (httpd_ws_recv_frame(req, &frame, frame.len) != ESP_OK) return ESP_FAIL;
    if (frame.type != HTTPD_WS_TYPE_TEXT && frame.type != HTTPD_WS_TYPE_BINARY) return ESP_OK;
    // Wait for room (a counting sender never needs to); TCP holds back the rest meanwhile.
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
             "motion controller (%s)\nGrbl 1.1 over ws://%s/ws (the web app) or TCP port %d (UGS, telnet).\n",
             kHostname, ip_, kTcpPort);
    httpd_resp_set_type(req, "text/plain");
    return httpd_resp_sendstr(req, text);
}

void on_close(httpd_handle_t, int fd) {
    xSemaphoreTake(clients_lock_, portMAX_DELAY);
    for (Client& c : clients_) {
        if (c.ws && c.fd == fd) c.fd = -1;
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

// ---- Raw TCP on port 23 ----

void start_tcp() {
    tcp_listen_ = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (tcp_listen_ < 0) return;
    int on = 1;
    setsockopt(tcp_listen_, SOL_SOCKET, SO_REUSEADDR, &on, sizeof on);
    sockaddr_in address = {};
    address.sin_family = AF_INET;
    address.sin_port = htons(kTcpPort);
    address.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(tcp_listen_, reinterpret_cast<sockaddr*>(&address), sizeof address) != 0 || listen(tcp_listen_, 2) != 0) {
        close(tcp_listen_);
        tcp_listen_ = -1;
        return;
    }
    fcntl(tcp_listen_, F_SETFL, O_NONBLOCK);
}

void tcp_poll(char* buffer, size_t size) {
    if (tcp_listen_ < 0) return;
    xSemaphoreTake(clients_lock_, portMAX_DELAY);
    const int fd = accept(tcp_listen_, nullptr, nullptr);
    if (fd >= 0) {
        int on = 1;
        setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &on, sizeof on);  // an ok at once, not batched
        if (!client_add(fd, false)) close(fd);
    }
    for (Client& c : clients_) {
        if (c.fd < 0 || c.ws || input_room() < size) continue;  // full: TCP holds the rest back
        const int n = recv(c.fd, buffer, size, MSG_DONTWAIT);
        if (n > 0) push_input(buffer, static_cast<size_t>(n));
        else if (n == 0 || (errno != EAGAIN && errno != EWOULDBLOCK)) client_drop(c);
    }
    xSemaphoreGive(clients_lock_);
}

// Adds output to every client's backlog (a WebSocket's as one text frame: unmasked, server
// to client), then sends what each can take now. Also called with nothing, to keep sending.
void clients_send(const char* data, size_t length) {
    xSemaphoreTake(clients_lock_, portMAX_DELAY);
    for (Client& c : clients_) {
        if (c.fd < 0) continue;
        if (c.ws && httpd_ws_get_fd_info(http_, c.fd) != HTTPD_WS_CLIENT_WEBSOCKET) {
            c.fd = -1;  // closing: the server has it
            continue;
        }
        if (length) {
            const size_t head = !c.ws ? 0 : length < 126 ? 2 : 4;
            if (c.used + head + length > kBacklog) {
                client_drop(c);  // too far behind
                continue;
            }
            char* at = c.backlog + c.used;
            if (head) {
                at[0] = static_cast<char>(0x81);  // final, text
                if (head == 2) {
                    at[1] = static_cast<char>(length);
                } else {
                    at[1] = 126;
                    at[2] = static_cast<char>(length >> 8);
                    at[3] = static_cast<char>(length & 0xFF);
                }
            }
            memcpy(at + head, data, length);
            c.used += head + length;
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
    // Installed here, so the UART's interrupt runs on core 0 too.
    uart_driver_install(kUart, 1024, 2048, 0, nullptr, 0);  // drained every millisecond
    load_credentials();
    start_wifi();
    start_http();
    start_tcp();
    static char buffer[1024];
    while (true) {
        if (input_room() >= 256) {
            const int n = uart_read_bytes(kUart, buffer, 256, 0);
            if (n > 0) push_input(buffer, static_cast<size_t>(n));
        }
        tcp_poll(buffer, 256);
        // Output: wait up to a tick for some, which is also this loop's pause.
        size_t n = xStreamBufferReceive(out_, buffer, sizeof buffer, 1);
        if (n) uart_write_bytes(kUart, buffer, n);
        clients_send(buffer, n);  // with nothing new, it still sends the backlogs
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
            esp_wifi_start();  // STA_START joins
            esp_wifi_set_ps(WIFI_PS_NONE);
            esp_wifi_set_max_tx_power(kMaxTxPowerQdbm);
        }
        const uint64_t disc = disconnected_at_;
        if (disc && !connected_ && ssid_[0] && now_us() - disc >= kRestartAfterUs) {
            say("[MSG:WiFi: still disconnected; restarting WiFi]\r\n");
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
                retry_at_ = now_us() + kRetryUs;  // fallback if no disconnect event arrives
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
    // Waits a little if the channels are behind; a reply is never dropped here.
    xStreamBufferSend(out_, text, length, pdMS_TO_TICKS(100));
    xSemaphoreGive(out_lock_);
}

bool dollar(const char* text, char* reply, size_t size, bool& error) {
    const auto is = [&](const char* name) { return !strncasecmp(text, name, strlen(name)); };
    const char* value = strchr(text, '=');
    if (is("$Sta/SSID")) {
        if (!value) {
            snprintf(reply, size, "$Sta/SSID=%s", ssid_);
            return true;
        }
        if (strlen(value + 1) > 32) {
            snprintf(reply, size, "the SSID is at most 32 characters");
            error = true;
            return true;
        }
        strcpy(ssid_, value + 1);
        error = !save_credential("ssid", ssid_);
    } else if (is("$Sta/Password")) {
        if (!value) {
            snprintf(reply, size, "$Sta/Password=%s", password_[0] ? "(set, not shown)" : "(none)");
            return true;
        }
        if (strlen(value + 1) > 64) {
            snprintf(reply, size, "the password is at most 64 characters");
            error = true;
            return true;
        }
        strcpy(password_, value + 1);
        error = !save_credential("password", password_);
    } else if (!strcasecmp(text, "$Net")) {
        health(reply, size);
        return true;
    } else if (!strcasecmp(text, "$Net/Rejoin")) {
        ++rejoins_;
        apply_at_ = now_us() + 100000;
        snprintf(reply, size, "joining again");
        return true;
    } else {
        return false;
    }
    if (error) {
        snprintf(reply, size, "couldn't save it");
        return true;
    }
    apply_at_ = now_us() + 500000;  // the I/O task joins with it
    snprintf(reply, size, "saved");
    return true;
}

void info(char* out, size_t size) {
    if (!ssid_[0]) snprintf(out, size, "[MSG:WiFi: no network: send $Sta/SSID= and $Sta/Password=]");
    else if (connected_) snprintf(out, size, "[MSG:WiFi: joined %s. ws://%s/ws, TCP %s:%d]", ssid_, ip_, ip_, kTcpPort);
    else snprintf(out, size, "[MSG:WiFi: joining %s]", ssid_);
}
}  // namespace net
