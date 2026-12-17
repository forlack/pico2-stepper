#pragma once
// Motion Protocol v1 controller for timer-driven boards (ESP32 and PC simulator):
// unified JSON control/telemetry + C1 Binary Cartesian streaming (protocol.hpp, protocol.cpp).
//
// Zero ASCII G-code parsing on the board: the host compiles G-code or paths into C1 binary
// frames (`0x02 'M'`), and MotionRunner executes them through the on-board kinematics engine.
#include <cstdint>

#include "motion_runner.hpp"
#include "platform.hpp"
#include "saved_config.hpp"
#include "timer_stepper.hpp"

class Controller {
public:
    Controller(Platform& p, const motion::Limits& limits) : p_(p), stepper_(p), limits_(limits) {}

    void start();  // once: loads the saved config and emits hello
    void poll();   // often: reads input, runs commands, drains C1 batches, plans, reports
    void on_timer() { stepper_.on_timer(); }  // from the platform's timer interrupt

    void handle(char* line);  // one text command
    TimerStepper& stepper() { return stepper_; }

private:
    struct Joined : motion::JoinedOutput {
        Controller* c = nullptr;
        const char* begin(double accel, double corner, double y_weight) override;
        const char* add(const motion::Move* moves, uint32_t count) override;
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
    enum class RunKind : uint8_t { None, Stream, Jog };

    void out(const char* format, ...);
    void reply(const char* error);
    void print_status(const char* type);
    void print_params();
    void print_saved();
    int sign(int axis) const { return wiring_.axis[axis].rev ? -1 : 1; }
    const char* apply(const Machine& m);
    const char* set_param(const char* name, const char* text);
    void feed_char(unsigned char c);
    bool stepper_finished();
    void handle_axes();
    void handle_cfg();
    void handle_pen(const char* what);
    // Motion Protocol v1 (protocol.cpp)
    static constexpr uint32_t kLineBudgetUs = 1000;
    static constexpr uint32_t kBinMaxPayload = 1536;
    static constexpr uint32_t kBinSlots = 3;
    struct BinFrame {
        uint8_t kind = 0, flags = 0;
        uint16_t seq = 0, len = 0, offset = 0;
        uint8_t data[kBinMaxPayload];
    };
    bool bin_full() const { return bin_tail_ - bin_head_ >= kBinSlots; }
    void bin_reset();
    void bin_byte(unsigned char c);
    void bin_drain();
    const char* ensure_stream();
    void handle_stream();
    void handle_hold();
    void handle_resume();
    void handle_cord();
    void handle_jog();
    void handle_telemetry();
    void handle_perf();
    void handle_wifi(const char* args);
    void current_xy(const TimerStatus& s, double xy[2], double cords[2]) const;
    const char* state_name(const TimerStatus& s) const;
    void poll_telemetry();

    void set_pen(bool down);
    const char* pen_name() const;
    const char* single_move(int32_t steps, double accel);

    Platform& p_;
    TimerStepper stepper_;
    motion::Limits limits_;
    Machine wiring_{};
    bool has_machine_ = false;
    bool pen_down_ = false;
    uint32_t pen_us_ = 0;
    Joined joined_;
    motion::MotionRunner runner_;
    motion::MoveHistory history_;
    saved_config::Upload upload_;
    uint8_t record_[saved_config::kRecordSize];

    // Planner / single-move settings (microsteps/s and microsteps/s²).
    double speed_ = 800, accel_ = 1600, start_ = 80, limit_us_ = 10, corner_ = 400;
    uint32_t queue_us_ = 20000;
    int64_t planned_steps_ = 0;
    RunKind run_kind_ = RunKind::None;

    char line_[256];
    size_t length_ = 0;
    bool overflow_ = false;

    // Performance counters (reported & reset by `perf`)
    uint64_t perf_parse_us_ = 0, perf_line_max_us_ = 0, fed_us_ = 0;
    uint32_t perf_lines_ = 0, perf_pushed_ = 0;

    // Push telemetry (0: off)
    uint8_t telemetry_hz_ = 0;
    uint64_t last_telemetry_us_ = 0;
    const char* last_state_ = nullptr;

    // C1 Binary Cartesian receiver
    BinFrame bin_queue_[kBinSlots];
    uint32_t bin_head_ = 0, bin_tail_ = 0;
    uint8_t bin_rx_state_ = 0;
    uint16_t bin_rx_pos_ = 0;
    uint8_t bin_rx_hdr_[8] = {};
    uint8_t bin_rx_crc_[4] = {};
    uint16_t stream_seq_ = 0;
};
