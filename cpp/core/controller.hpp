#pragma once
// The serial commands of a board without PIO: the same protocol as the Pico firmware
// (cpp/README.md, "Terminal"), so the dashboard works with either. One text command per
// line in, one JSON object per line out. Plain C++ on top of Platform, used by the ESP32
// firmware (esp32/) and the PC simulator (sim/).
//
// The board starts with the config saved in its storage, or with no machine until the
// dashboard sends one (`axes`). Not here: the Pico's benchmark commands (bench, spin,
// profile, batch_steps) and its default-pin shortcuts (driver, xy).
#include <cstdint>

#include "gcode_runner.hpp"
#include "platform.hpp"
#include "saved_config.hpp"
#include "timer_stepper.hpp"

class Controller {
public:
    static constexpr uint64_t kHostTimeoutUs = 1000000;  // joined moves stop without commands

    Controller(Platform& p, const gcode::Limits& limits) : p_(p), stepper_(p), limits_(limits) {}

    void start();  // once: loads the saved config
    void poll();   // often: reads serial, runs commands, plans, reports
    void on_timer() { stepper_.on_timer(); }  // from the platform's timer interrupt

    void handle(char* line);  // one command (the PC tests call this directly)
    TimerStepper& stepper() { return stepper_; }

private:
    struct Joined : JoinedOutput {
        Controller* c = nullptr;
        const char* begin(double accel, double corner, double y_weight) override;
        const char* add(const gcode::Move* moves, uint32_t count) override;
        const char* end() override;
        uint32_t free_moves() override;
        uint32_t max_batch() override;
        bool moving() override;
        int64_t position(int axis) override;
        uint64_t now_us() override;
    };

    void out(const char* format, ...);
    void reply(const char* error);
    void reply_room(const char* error);
    void print_status(const char* type);
    void print_params();
    void print_saved();
    int sign(int axis) const { return wiring_.axis[axis].rev ? -1 : 1; }
    const char* apply(const Machine& m);
    const char* set_param(const char* name, const char* text);
    void handle_axes();
    void handle_cfg();
    void handle_joined(bool moves);
    void handle_gcode();
    const char* single_move(int32_t steps, double accel);

    Platform& p_;
    TimerStepper stepper_;
    gcode::Limits limits_;
    Machine wiring_{};
    bool has_machine_ = false;
    Joined joined_;
    GcodeRunner runner_;
    saved_config::Upload upload_;
    uint8_t record_[saved_config::kRecordSize];

    // Settings, as the Pico's: microsteps/s and microsteps/s².
    double speed_ = 800, accel_ = 1600, start_ = 80, limit_us_ = 10, corner_ = 400;
    uint32_t queue_us_ = 20000;
    int64_t planned_steps_ = 0;
    double joined_weight_ = 1;  // the Y weight from join begin, for the config's caps

    char line_[256];
    size_t length_ = 0;
    bool overflow_ = false;
    uint64_t last_command_ = 0;
};
