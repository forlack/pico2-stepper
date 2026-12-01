#pragma once
#include <cstdint>

#include "hardware/pio.h"
#include "pico/time.h"
#include "planner.hpp"

enum class MoveResult { None, Complete, Stopped, Aborted, Underrun, CountMismatch };

struct StepperStatus {
    bool enabled, dry_run, moving, position_certain;
    int64_t position;          // from edges counted on the STEP pin
    double planned_speed;      // speed at the end of the newest queued packet
    uint32_t planned_steps, emitted_steps;
    uint64_t planned_us, elapsed_us;
    uint32_t queued_packets;
    uint32_t planned_packets;
    uint32_t late_steps;       // A2: steps that could not meet the timing limit
    MoveResult result;
};

// Which PIO program makes the pulses. See stepper.pio.
enum class PulseProgram { WaitAfter, WaitBefore, Fast };

// Benchmark pulses. Far too fast for a driver, so they are dry run only.
struct BenchPulse {
    uint32_t period = 0;    // clock cycles per step. 0 = normal driver-safe pulses
    bool fast = false;      // step_fast program (at least 3 cycles instead of 5)
    bool fast_pad = false;  // fast slew rate and 12 mA drive on the STEP pin
};

// Time spent inside motion code, in CPU cycles. Leaves out interrupt entry and
// exit and the SDK's timer code. spin() includes those.
struct CycleStat {
    uint32_t count = 0, max = 0;
    uint64_t total = 0;
};
struct Profile {
    CycleStat tick;  // whole refill tick, including planning
    CycleStat plan;  // one packet
    CycleStat dma;   // one DMA interrupt
};

struct SpinResult {
    uint64_t elapsed_us;
    bool moving_start, moving_end;
};

// planner -> RAM ring -> DMA -> PIO TX FIFO -> STEP pin.
// A 1 ms absolute-schedule timer refills the ring. Use from core 0 only.
// Only one instance is supported.
class PioBatchStepper {
public:
    PioBatchStepper();
    static void init_pins_safe();  // call first: driver off, STEP low
    void init();

    const char* enable();  // these return nullptr on success, or an error
    const char* disable();
    const char* set_dry_run(bool on);
    const char* move(int32_t steps, const MotionParams& params, uint32_t queue_us,
                     const BenchPulse& bench = {});

    // Runs a fixed loop from RAM and times it. Motion interrupts make it take
    // longer, which gives their total CPU cost. Dry run only. timer_off stops the
    // refill timer during the loop, for a true idle baseline (not while moving).
    const char* spin(uint32_t iterations, bool timer_off, SpinResult& out);
    Profile profile();  // since the last move started
    const char* zero();
    void stop();           // controlled: ramps down. A2 first takes back unsent packets
    void abort();          // immediate: drops queued steps, driver stays enabled

    StepperStatus status();
    bool take_finished();  // true once after each move ends

private:
    static constexpr uint32_t kRingSize = 128;   // packets, power of two
    static constexpr uint32_t kMaxDmaPackets = 4;
    struct Words { uint32_t count_minus_1, low_delay; };
    static_assert(sizeof(Words) == 8);

    static bool timer_callback(repeating_timer_t* timer);
    static void dma_irq();
    void tick();
    void fill(uint32_t max_cycles);
    bool can_commit() const;
    void take_back_unsent();
    void start_dma();
    void service_dma();
    void on_dma_done();
    void start_timer();
    void configure_pulses(const BenchPulse& bench, bool merged);
    void reset_generator();
    void halt(MoveResult result);
    void finish(MoveResult result);
    void clear_stall();
    bool stalled() const;
    uint32_t read_edges();
    uint32_t packet_cycles(const Words& words) const;

    static PioBatchStepper* instance_;
    PIO pio_ = pio0;
    uint sm_ = 0, counter_sm_ = 0, offset_ = 0, before_offset_ = 0, fast_offset_ = 0;
    int dma_ = -1;
    uint32_t clock_hz_, high_delay_;
    uint32_t fixed_cycles_;  // step period minus the low delay
    PulseProgram program_ = PulseProgram::WaitAfter;
    Profile profile_{};
    Planner planner_;
    repeating_timer_t timer_{};

    Words ring_[kRingSize]{};
    Planner::Mark marks_[kRingSize]{};  // A2: the planner just before each packet
    uint32_t head_ = 0, tail_ = 0, dma_packets_ = 0;  // head/tail run freely
    uint64_t queued_cycles_ = 0, queue_target_cycles_ = 0;
    uint64_t committed_cycles_ = 0;  // A2: all motion sent to DMA in this move
    bool merged_ = false;            // this move uses A2

    bool enabled_ = false, dry_run_ = false, moving_ = false;
    bool stop_requested_ = false, stall_armed_ = false, drain_check_ = false;
    bool finished_event_ = false, position_certain_ = true;
    int direction_ = 1;
    int64_t position_ = 0;
    uint32_t start_edges_ = 0, emitted_ = 0, planned_packets_ = 0;
    uint64_t start_us_ = 0, elapsed_us_ = 0;
    MoveResult result_ = MoveResult::None;
};
