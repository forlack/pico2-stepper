// A simulated ESP32 for tests: the real core (core/controller.*, core/timer_stepper.*,
// the planner and G-code) on a PC, with real-time timer callbacks instead of a hardware
// timer. It opens a pseudo-terminal and prints its path, so the dashboard can connect to it
// like a board on USB. Every pin change goes to a log, for tests to check the steps.
//
//   sim_board [--log FILE] [--storage FILE]
//   prints "/dev/pts/N", then runs until killed
//
// Pin log lines: "TIME_US PIN LEVEL" for a pin, "TIME_US step PIN" for a STEP pulse and
// "TIME_US coils P1,P2,P3,P4 PATTERN" for a ULN2003 and "TIME_US servo PIN US" for a pen
// servo's pulse width (0: stopped).
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>

#include "controller.hpp"
#include "esp32_pins.hpp"

namespace {
class SimPlatform : public Platform {
public:
    SimPlatform(int fd, FILE* log, std::string storage) : fd_(fd), log_(log), storage_(std::move(storage)) {}

    uint64_t now_us() override {
        return std::chrono::duration_cast<std::chrono::microseconds>(clock::now() - start_).count();
    }
    uint32_t timer_hz() const override { return 10000000; }  // as the ESP32 build
    uint64_t ticks() override {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(clock::now() - start_).count() / 100;
    }
    void arm(uint64_t tick) override { armed_ = true, alarm_ = tick; }
    void disarm() override { armed_ = false; }
    bool due() {  // the "interrupt": the main loop calls on_timer() when this is true
        if (!armed_ || ticks() < alarm_) return false;
        armed_ = false;
        return true;
    }
    uint64_t alarm() const { return armed_ ? alarm_ : UINT64_MAX; }

    void pin_output(int pin, bool level) override { pin_write(pin, level); }
    void pin_write(int pin, bool level) override { logf("%llu %d %d\n", now(), pin, level ? 1 : 0); }
    void write_coils(const int pins[4], uint32_t pattern) override {
        logf("%llu coils %d,%d,%d,%d %lu\n", now(), pins[0], pins[1], pins[2], pins[3], (unsigned long)pattern);
    }
    void step_pulse(int pin) override { logf("%llu step %d\n", now(), pin); }
    bool servo_start(int) override { return true; }
    void servo_write(int pin, uint32_t us) override { logf("%llu servo %d %lu\n", now(), pin, (unsigned long)us); }
    void servo_stop(int pin) override { logf("%llu servo %d 0\n", now(), pin); }
    void delay_us(uint32_t) override {}

    void lock() override {}  // one thread: the "interrupt" runs between main-loop steps
    void unlock() override {}

    bool load_record(uint8_t* out) override {
        FILE* f = storage_.empty() ? nullptr : fopen(storage_.c_str(), "rb");
        if (!f) return false;
        const size_t n = fread(out, 1, saved_config::kRecordSize, f);
        fclose(f);
        return n == saved_config::kRecordSize;
    }
    bool save_record(const uint8_t* record) override {
        FILE* f = storage_.empty() ? nullptr : fopen(storage_.c_str(), "wb");
        if (!f) return storage_.empty();  // no file: keep nothing, but say it worked
        const size_t n = fwrite(record, 1, saved_config::kRecordSize, f);
        fclose(f);
        return n == saved_config::kRecordSize;
    }
    bool erase_record() override { return storage_.empty() || remove(storage_.c_str()) == 0 || true; }

    int read_char() override {
        unsigned char c;
        return read(fd_, &c, 1) == 1 ? c : -1;
    }
    void write(const char* text, size_t length) override {
        while (length) {
            const ssize_t n = ::write(fd_, text, length);
            if (n <= 0) return;
            text += n;
            length -= static_cast<size_t>(n);
        }
    }
    const char* name() const override { return "esp32"; }

private:
    using clock = std::chrono::steady_clock;
    unsigned long long now() { return static_cast<unsigned long long>(now_us()); }
    void logf(const char* format, ...) __attribute__((format(printf, 2, 3))) {
        if (!log_) return;
        va_list args;
        va_start(args, format);
        vfprintf(log_, format, args);
        va_end(args);
    }

    int fd_;
    FILE* log_;
    std::string storage_;
    clock::time_point start_ = clock::now();
    bool armed_ = false;
    uint64_t alarm_ = 0;
};
}  // namespace

int main(int argc, char** argv) {
    const char* log_path = nullptr;
    std::string storage;
    for (int i = 1; i + 1 < argc; i += 2) {
        if (!strcmp(argv[i], "--log")) log_path = argv[i + 1];
        else if (!strcmp(argv[i], "--storage")) storage = argv[i + 1];
    }
    const int fd = posix_openpt(O_RDWR | O_NOCTTY);
    if (fd < 0 || grantpt(fd) || unlockpt(fd)) return 1;
    termios t;
    tcgetattr(fd, &t);
    cfmakeraw(&t);
    tcsetattr(fd, TCSANOW, &t);
    fcntl(fd, F_SETFL, O_NONBLOCK);
    printf("%s\n", ptsname(fd));
    fflush(stdout);
    FILE* log = log_path ? fopen(log_path, "w") : nullptr;
    if (log) setvbuf(log, nullptr, _IOLBF, 0);

    esp32_pins::use_rules();
    SimPlatform platform(fd, log, storage);
    motion::Limits limits;
    limits.max_speed = 40000;  // the ESP32's, a step interrupt every 25 us at most
    limits.max_path_speed = 60000;
    static Controller controller(platform, limits);
    controller.start();
    while (true) {
        if (platform.due()) controller.on_timer();
        controller.poll();
        // Sleep until the next step or 200 us, whichever is sooner.
        const uint64_t alarm = platform.alarm(), now = platform.ticks();
        if (alarm > now + 2000) {
            pollfd p{fd, POLLIN, 0};
            const uint64_t wait_ticks = alarm == UINT64_MAX ? 2000 : std::min<uint64_t>(alarm - now - 1000, 2000);
            poll(&p, 1, 0);
            std::this_thread::sleep_for(std::chrono::nanoseconds(wait_ticks * 100));
        }
    }
}
