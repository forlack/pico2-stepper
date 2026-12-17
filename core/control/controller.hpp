#pragma once
// The serial commands of a board without PIO: the same protocol as the Pico firmware
// (boards/pico/README.md, "Terminal"), so the dashboard works with either. One text command per
// line in, one JSON object per line out. It also speaks Grbl 1.1 to G-code senders (grbl.hpp,
// grbl.cpp), and tells the two apart by what they send. Plain C++ on top of Platform, used by the ESP32
// firmware (boards/esp32/) and the PC simulator (sim/).
//
// The board starts with the config saved in its storage, or with no machine until the
// dashboard sends one (`axes`). A config with a pen drives a servo (Platform::servo_*):
// `pen up|down|US`, pen changes in G-code, and Stop, Abort and a lost host lift it. Not here: the Pico's benchmark commands (bench, spin,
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
    bool grbl_mode() const { return mode_ == Mode::Grbl; }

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
        const char* pen(bool down, double& wait_seconds) override;
        bool pen_down() override;
        bool resting() override;
        void steps_made(uint64_t counts[2]) override;
        void keep_fed() override;
    };
    enum class Mode { Grbl, Json };
    // Grbl lines waiting for room. $I reports kRxBuffer: a sender counting to it never fills
    // the last kRxReserve bytes, so poll() always keeps reading and !, ~ and ? act at once.
    static constexpr uint32_t kRxBuffer = 4096, kRxReserve = 512, kFifo = kRxBuffer + kRxReserve;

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
    void handle_pen(const char* what);
    // Grbl (grbl.cpp)
    void to_grbl();
    void to_json();
    void grbl_char(unsigned char c);
    void grbl_realtime(unsigned char c);
    bool fifo_push(const char* line);
    uint32_t fifo_free() const;
    void grbl_lines();
    bool stepper_finished();
    // Time for parsing Grbl lines in one poll, so the planner and step rings get their turn.
    static constexpr uint32_t kLineBudgetUs = 1000;
    bool grbl_line(const char* text);    // false: no room yet, try it again
    bool grbl_dollar(const char* text);  // the same
    const char* grbl_stream();           // starts the stream if it isn't running
    void grbl_ok();
    void grbl_error(const char* message);
    void grbl_banner();
    void grbl_status();
    void grbl_settings();
    void set_pen(bool down);  // nothing without a pen
    const char* pen_name() const;
    const char* single_move(int32_t steps, double accel);

    Platform& p_;
    TimerStepper stepper_;
    gcode::Limits limits_;
    Machine wiring_{};
    bool has_machine_ = false;
    bool pen_down_ = false;
    uint32_t pen_us_ = 0;  // the pulse width now, 0: no pen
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
    // $Perf: parsing Grbl lines (less the keep_fed() refills inside it)
    uint64_t perf_parse_us_ = 0, perf_line_max_us_ = 0, fed_us_ = 0;
    uint32_t perf_lines_ = 0, perf_pushed_ = 0;

    Mode mode_ = Mode::Grbl;
    MoveHistory history_;  // for a feed hold
    char grbl_line_[256];
    size_t grbl_length_ = 0;
    bool grbl_overflow_ = false;
    char fifo_[kFifo];
    uint32_t fifo_head_ = 0, fifo_tail_ = 0;
};
