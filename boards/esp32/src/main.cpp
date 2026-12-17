// ESP32 firmware: the shared motion-controller core (core/control, core/motion) on an ESP32
// dev board, with step method D: a 10 MHz hardware timer interrupt makes each step.
//
//   core 0, net.cpp: USB serial (UART0, 115200), WiFi, ws://<board>/ws and TCP port 23, all
//     passed to and from the controller through two stream buffers
//   core 1, main loop: the controller: commands, config, G-code, and planning and filling the
//     step rings (TimerStepper::poll)
//   core 1, gptimer alarm: steps at their times (TimerStepper::on_timer)
//   NVS: the saved config, and the WiFi credentials
//   LEDC: a pen servo, 50 pulses a second
//
// So nothing on core 0 (WiFi, sockets, the UART) can delay a step. Pin writes go straight to
// the GPIO registers, so all four ULN2003 coils on GPIO 0-31 change in one write.
#include <cstring>

#include "controller.hpp"
#include "driver/gpio.h"
#include "driver/gptimer.h"
#include "driver/ledc.h"
#include "esp32_pins.hpp"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "net.hpp"
#include "nvs_flash.h"
#include "soc/gpio_reg.h"

namespace {
constexpr uint32_t kTimerHz = 10000000;
constexpr const char* kNvsSpace = "stepper";
constexpr const char* kNvsKey = "cfg";

Controller* controller = nullptr;

bool IRAM_ATTR on_alarm(gptimer_handle_t, const gptimer_alarm_event_data_t*, void*) {
    controller->on_timer();
    return false;
}

class EspPlatform : public Platform {
public:
    void init() {
        gptimer_config_t config = {};
        config.clk_src = GPTIMER_CLK_SRC_DEFAULT;
        config.direction = GPTIMER_COUNT_UP;
        config.resolution_hz = kTimerHz;
        gptimer_new_timer(&config, &timer_);
        gptimer_event_callbacks_t callbacks = {};
        callbacks.on_alarm = on_alarm;
        gptimer_register_event_callbacks(timer_, &callbacks, nullptr);
        gptimer_enable(timer_);
        gptimer_start(timer_);
    }

    uint64_t now_us() override { return static_cast<uint64_t>(esp_timer_get_time()); }
    uint32_t timer_hz() const override { return kTimerHz; }
    uint64_t ticks() override {
        uint64_t count = 0;
        gptimer_get_raw_count(timer_, &count);
        return count;
    }
    void arm(uint64_t tick) override {
        // An alarm already past would never fire, so make it a moment from now.
        const uint64_t soon = ticks() + 20;
        gptimer_alarm_config_t alarm = {};
        alarm.alarm_count = tick > soon ? tick : soon;
        gptimer_set_alarm_action(timer_, &alarm);
    }
    void disarm() override { gptimer_set_alarm_action(timer_, nullptr); }

    void pin_output(int pin, bool level) override {
        gpio_reset_pin(static_cast<gpio_num_t>(pin));
        pin_write(pin, level);
        gpio_set_direction(static_cast<gpio_num_t>(pin), GPIO_MODE_OUTPUT);
    }
    void IRAM_ATTR pin_write(int pin, bool level) override {
        if (pin < 32) REG_WRITE(level ? GPIO_OUT_W1TS_REG : GPIO_OUT_W1TC_REG, 1u << pin);
        else REG_WRITE(level ? GPIO_OUT1_W1TS_REG : GPIO_OUT1_W1TC_REG, 1u << (pin - 32));
    }
    void IRAM_ATTR write_coils(const int pins[4], uint32_t pattern) override {
        uint32_t on[2] = {0, 0}, off[2] = {0, 0};
        for (int k = 0; k < 4; ++k) {
            const int pin = pins[k];
            uint32_t* to = (pattern >> k) & 1 ? on : off;
            to[pin < 32 ? 0 : 1] |= 1u << (pin & 31);
        }
        // Off first, then on: a coil is never on with the wrong neighbour.
        if (off[0]) REG_WRITE(GPIO_OUT_W1TC_REG, off[0]);
        if (off[1]) REG_WRITE(GPIO_OUT1_W1TC_REG, off[1]);
        if (on[0]) REG_WRITE(GPIO_OUT_W1TS_REG, on[0]);
        if (on[1]) REG_WRITE(GPIO_OUT1_W1TS_REG, on[1]);
    }
    void IRAM_ATTR step_pulse(int pin) override {
        pin_write(pin, true);
        esp_rom_delay_us(2);
        pin_write(pin, false);
    }
    void delay_us(uint32_t us) override {
        if (us >= 1000) vTaskDelay(pdMS_TO_TICKS(us / 1000));
        else esp_rom_delay_us(us);
    }

    // One hobby servo on LEDC channel 0: 50 Hz, 14 bits (about 1.2 us a count).
    bool servo_start(int pin) override {
        ledc_timer_config_t timer = {};
        timer.speed_mode = LEDC_LOW_SPEED_MODE;
        timer.duty_resolution = LEDC_TIMER_14_BIT;
        timer.timer_num = LEDC_TIMER_0;
        timer.freq_hz = 50;
        timer.clk_cfg = LEDC_AUTO_CLK;
        if (ledc_timer_config(&timer) != ESP_OK) return false;
        if (servo_pin_ >= 0 && servo_pin_ != pin) servo_stop(servo_pin_);  // one servo
        ledc_channel_config_t channel = {};
        channel.gpio_num = pin;
        channel.speed_mode = LEDC_LOW_SPEED_MODE;
        channel.channel = LEDC_CHANNEL_0;
        channel.timer_sel = LEDC_TIMER_0;
        channel.duty = 0;  // no pulses until servo_write
        if (ledc_channel_config(&channel) != ESP_OK) return false;
        servo_pin_ = pin;
        return true;
    }
    void servo_write(int pin, uint32_t us) override {
        if (pin != servo_pin_) return;
        const uint32_t duty = static_cast<uint32_t>((static_cast<uint64_t>(us) << 14) / 20000);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    }
    void servo_stop(int pin) override {
        if (pin != servo_pin_) return;
        ledc_stop(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
        gpio_reset_pin(static_cast<gpio_num_t>(pin));
        servo_pin_ = -1;
    }

    // The step interrupt runs on this core, so turning interrupts off keeps it out.
    void lock() override { portENTER_CRITICAL(&mux_); }
    void unlock() override { portEXIT_CRITICAL(&mux_); }

    bool load_record(uint8_t* out) override {
        nvs_handle_t h;
        if (nvs_open(kNvsSpace, NVS_READONLY, &h) != ESP_OK) return false;
        size_t size = saved_config::kRecordSize;
        const bool ok = nvs_get_blob(h, kNvsKey, out, &size) == ESP_OK && size == saved_config::kRecordSize;
        nvs_close(h);
        return ok;
    }
    bool save_record(const uint8_t* record) override {
        nvs_handle_t h;
        if (nvs_open(kNvsSpace, NVS_READWRITE, &h) != ESP_OK) return false;
        const bool ok = nvs_set_blob(h, kNvsKey, record, saved_config::kRecordSize) == ESP_OK &&
                        nvs_commit(h) == ESP_OK;
        nvs_close(h);
        return ok;
    }
    bool erase_record() override {
        nvs_handle_t h;
        if (nvs_open(kNvsSpace, NVS_READWRITE, &h) != ESP_OK) return false;
        const esp_err_t err = nvs_erase_key(h, kNvsKey);
        const bool ok = (err == ESP_OK || err == ESP_ERR_NVS_NOT_FOUND) && nvs_commit(h) == ESP_OK;
        nvs_close(h);
        return ok;
    }

    int read_char() override {
        if (next_ == end_) {
            next_ = 0;
            end_ = net::read(input_, sizeof input_);
            if (!end_) return -1;
        }
        return static_cast<unsigned char>(input_[next_++]);
    }
    void write(const char* text, size_t length) override { net::write(text, length); }
    const char* name() const override { return "esp32"; }
    bool dollar(const char* text, char* reply, size_t size, bool& error) override {
        return net::dollar(text, reply, size, error);
    }
    void info(char* out, size_t size) override { net::info(out, size); }

private:
    gptimer_handle_t timer_ = nullptr;
    int servo_pin_ = -1;
    char input_[256];
    size_t next_ = 0, end_ = 0;
    portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
};

EspPlatform platform;

void run(void*) {
    // The timer's interrupt goes to the core that sets it up: this one.
    platform.init();
    esp32_pins::use_rules();
    gcode::Limits limits;
    limits.max_speed = 40000;  // a step interrupt every 25 us at most, per axis
    limits.max_path_speed = 60000;
    static Controller c(platform, limits);
    controller = &c;
    c.start();
    while (true) {
        c.poll();
        vTaskDelay(1);  // 1 ms: the step rings hold 100 ms
    }
}
}  // namespace

extern "C" void app_main() {
    esp_err_t err = nvs_flash_init();  // the saved config, the WiFi credentials, and WiFi itself
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    net::start();  // core 0: serial, WiFi, sockets
    xTaskCreatePinnedToCore(run, "motion", 8192, nullptr, 5, nullptr, 1);
}
