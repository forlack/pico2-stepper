#pragma once
// Joined moves for one or two motors on a board without PIO (the ESP32, and the PC
// simulator), with step method D: a hardware timer interrupt makes each step at its time.
// Plain C++: the board's pins, timer and lock come from Platform.
//
//   moves -> MultiAxis (look-ahead, then packets for each axis, as on the Pico)
//         -> poll(): a small ring of packets per axis, up to 5 ms ahead
//         -> on_timer(): steps at their times, then arms the timer for the next one
//
// A packet is `count` steps, one every `period` ticks after its start, or a wait of
// `period` ticks. A ULN2003 step writes the next coil pattern to IN1-IN4 at once; an A4988
// step is a STEP pulse. Stop takes back packets not yet in the ring and brakes along the
// path, as on the Pico. One motor is X alone.
#include <atomic>
#include <cstdint>

#include "machine.hpp"
#include "multi_axis.hpp"
#include "platform.hpp"

enum class StepResult { None, Complete, Stopped, Aborted, Underrun, HostTimeout };
const char* step_result_name(StepResult r);

struct TimerStatus {
    bool enabled, dry_run, moving, position_certain;
    int64_t position[2];
    uint32_t free_moves, segments, late_steps;
    uint64_t elapsed_us;
    StepResult result;
    uint32_t coils[2];   // ULN2003 axes: the pattern on IN1-IN4, IN1 = bit 0
    uint32_t steps[2];   // made in this set of joined moves
};

class TimerStepper {
public:
    static constexpr int32_t kMaxSteps = 1 << 23;  // per move and axis, exact as a float
    static constexpr uint32_t kRing = 256;         // packets per axis, power of two
    // Motion in the rings, which a stop can't take back: braking starts after it. Enough
    // that a slow parse (a long wall-plotter line) can't run them dry. `set commit_us`.
    static constexpr uint32_t kCommitUs = 100000;
    static constexpr uint32_t kLeadUs = 2000;      // from starting output to the first step
    static constexpr uint32_t kStartDelayUs = 100000;
    static constexpr uint32_t kPlanBudgetUs = 2000;  // most planning in one poll()
    static constexpr uint32_t kEnableDelayUs = 2000;

    explicit TimerStepper(Platform& p) : p_(p) {}

    const char* start(const Machine& m);  // its axes and pins. Driver off, not moving
    int axes() const { return axes_; }

    const char* enable();  // these return nullptr on success, or an error
    const char* disable();
    const char* set_dry_run(bool on);
    const char* zero();

    // accel and corner speed are along the path in X microsteps. y_weight: X microsteps
    // per Y microstep of travel. limit_us: the most a step may be off its ideal time.
    void set_commit_us(uint32_t us) { commit_us_ = us; }  // from the next begin_joined()
    uint32_t commit_us() const { return commit_us_; }
    const char* begin_joined(double accel, double corner_speed, double y_weight, double limit_us,
                             uint32_t queue_us);
    struct Move { int32_t d[2]; double speed; };
    const char* add_joined(const Move* moves, uint32_t count);  // all or none
    const char* end_joined();
    bool joined_active();
    // Joined moves are open, but every move given has been made: at rest, waiting for more.
    bool resting();
    uint32_t free_moves();

    void stop(StepResult reason = StepResult::Stopped);  // brakes along the path
    void abort();                                        // stops at once. Driver stays on

    void poll();      // often, from the main loop: plans and fills the rings
    void on_timer();  // from the platform's timer interrupt

    TimerStatus status();
    bool take_finished();  // true once after each set of joined moves ends

    // Since the last call ($Perf): the least motion left in an axis's ring when poll()
    // came to refill it (the margin before an underrun), the longest gap between polls
    // while steps went out, and underruns.
    struct Perf { int64_t lead_min_us; uint64_t gap_max_us; uint32_t underruns; };
    Perf take_perf();

private:
    struct Packet { uint32_t count, period; bool forward; int64_t when; };
    struct Axis {
        AxisConfig cfg;
        Packet ring[kRing];
        std::atomic<uint32_t> head{0}, tail{0};  // poll() adds at head, on_timer() takes at tail
        std::atomic<bool> no_more{false};        // poll(): the planner has nothing more for it
        int64_t committed = 0;                   // poll(): the end of the newest packet in the ring
        // on_timer() only, apart from start_output()
        Packet now{};
        uint32_t done = 0;                       // steps of `now` made
        int64_t next = 0;                        // the next event, in segment ticks
        bool idle = true;
        int dir = 1;
        volatile int64_t position = 0;
        volatile uint32_t steps = 0;
        int64_t coil_phase = 0;                  // added to a position to pick the coil pattern
    };

    void start_segment();
    void start_output();
    void send(int i, int64_t now);
    bool pop(Axis& a);
    void advance(Axis& a);
    void make_step(Axis& a);
    void halt(StepResult result);
    void finish(StepResult result);
    void set_coils(int i, bool on);
    void set_enable(bool on);
    uint32_t coil_pattern(const Axis& a) const;
    bool uln(int i) const { return axes_list_[i].cfg.type == AxisType::Uln2003; }
    int64_t played_ticks();

    Platform& p_;
    MultiAxis planner_{2, 0};  // no packet overhead: the timer starts each step itself
    Axis axes_list_[2];
    int axes_ = 0;
    bool started_ = false;

    bool enabled_ = false, dry_run_ = false, moving_ = false, position_certain_ = true;
    bool segment_running_ = false, prefilling_ = false, stop_requested_ = false;
    volatile bool output_running_ = false, output_done_ = false, underrun_ = false;
    bool finished_event_ = false;
    StepResult stop_reason_ = StepResult::Stopped, result_ = StepResult::None;
    int64_t position_before_dry_[2]{};
    uint64_t start_tick_ = 0;   // the timer's count at segment time 0
    volatile int64_t event_ = 0;  // the event the timer is armed for, in segment ticks
    uint64_t start_us_ = 0, first_waiting_us_ = 0, elapsed_before_ = 0, elapsed_us_ = 0;
    int64_t commit_ticks_ = 0;
    uint32_t commit_us_ = kCommitUs;
    uint32_t segments_ = 0;
    uint64_t perf_last_poll_us_ = 0, perf_gap_max_us_ = 0;
    int64_t perf_lead_min_ = INT64_MAX;  // ticks
    uint32_t perf_underruns_ = 0;
};
