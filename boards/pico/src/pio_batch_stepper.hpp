#pragma once
#include <cstdint>

#include "hardware/pio.h"
#include "machine.hpp"
#include "path_planner.hpp"
#include "pico/time.h"
#include "planner.hpp"

enum class MoveResult { None, Complete, Stopped, Aborted, Underrun, CountMismatch, HostTimeout };

struct StepperStatus {
    bool enabled, dry_run, moving, position_certain;
    int64_t position;          // from edges counted on the STEP pin
    double planned_speed;      // speed at the end of the newest queued packet
    uint32_t planned_steps, emitted_steps;
    uint64_t planned_us, elapsed_us;
    uint32_t queued_packets;
    uint32_t planned_packets;
    uint32_t late_steps;       // A2: steps that could not meet the timing limit
    bool joined;               // joined moves are being used, even if waiting for some
    uint32_t free_moves, segments;
    bool dir_pin;              // the real level on the DIR pin
    uint32_t cores;            // used by the newest move
    MoveResult result;
    uint32_t coils;            // ULN2003: the real levels on IN1-IN4, IN1 = bit 0
};

// What the motor is wired to. Only that driver's PIO programs are loaded.
//   A4988:   EN, STEP and DIR on GP2-GP4 (any STEP/DIR driver)
//   Uln2003: 28BYJ-48 through a ULN2003 board, IN1-IN4 on GP6-GP9. EN stays high, and
//            STEP and DIR stay low and aren't used.
//   None:    no programs, so X/Y mode (xy_stepper) can use the PIO blocks.
enum class Driver { A4988, Uln2003, None };

// Which PIO program makes the pulses. See stepper.pio.
enum class PulseProgram { WaitAfter, WaitBefore, Joined, Fast };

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
    CycleStat feed;  // two cores: one round of look-ahead, on core 0
    uint32_t waits = 0;  // two cores: refills that had to wait for look-ahead
};

struct SpinResult {
    uint64_t elapsed_us;
    bool moving_start, moving_end;
};

// planner -> RAM ring -> DMA -> PIO TX FIFO -> STEP pin.
// A 1 ms absolute-schedule timer refills the ring. Only call this from core 0.
// Only one instance is supported.
//
// Everything runs on core 0, except joined moves with two cores. Then core 1 does the
// refills, packing and DMA interrupt, and core 0 does look-ahead and commands.
class PioBatchStepper {
public:
    PioBatchStepper();
    static void init_pins_safe();  // call first: the default pins off and low
    void init();                   // starts with the A4988 programs, on the default pins

    // Loads only this driver's PIO programs, on its pins. Type None unloads them. Only
    // while not moving and with the driver off.
    const char* set_driver(const AxisConfig& axis);
    static void drive_pin(int pin, bool level);  // a plain output at this level
    Driver driver() const { return driver_; }
    bool half_step() const { return half_step_; }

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

    // Joined moves. Output starts by itself. begin_joined() stays active, even while
    // waiting for moves, until end_joined() has been called and they have all finished,
    // or until stop(), abort() or an error.
    const char* begin_joined(double accel, double limit_us, uint32_t queue_us, bool two_cores);
    struct JoinedMove { int32_t steps; double speed; };
    const char* add_joined(const JoinedMove* moves, uint32_t count);  // adds all or none
    const char* end_joined();
    bool joined_active();

    void stop(MoveResult reason = MoveResult::Stopped);  // controlled: ramps down. A2 first takes back unsent packets
    void abort();          // immediate: drops queued steps, driver stays enabled

    StepperStatus status();
    bool take_finished();  // true once after each move ends

private:
    static constexpr uint32_t kRingSize = 128;   // packets, power of two
    static constexpr uint32_t kMaxDmaPackets = 4;
    struct Words { uint32_t count_minus_1, low_delay; };
    static_assert(sizeof(Words) == 8);

    static bool timer_callback(repeating_timer_t* timer);
    static bool core1_timer_callback(repeating_timer_t* timer);
    static void dma_irq();  // on both cores, but only one gets it at a time
    static void core1_main();
    void feed_look_ahead();
    void route_dma_irq(bool two_cores);
    void tick();
    void fill(uint32_t max_cycles);
    bool can_commit() const;
    void take_back_unsent();
    void remove_unsent(uint32_t first);
    uint64_t played_cycles() const;
    void tick_joined();
    void fill_joined(uint32_t max_cycles);
    void start_segment();
    void log_direction(const Words& words);
    int64_t progress(uint32_t edges) const;
    enum class Output { Running, Ending, Drained, Failed };
    Output check_output(bool all_sent);
    void release_dir();
    void start_dma();
    void service_dma();
    void on_dma_done();
    void start_timer();
    void configure_pulses(const BenchPulse& bench, PulseProgram program);
    void reset_generator();
    void halt(MoveResult result);
    void finish(MoveResult result);
    void clear_stall();
    bool stalled() const;
    uint32_t read_edges();
    uint32_t packet_cycles(const Words& words) const;
    bool uln() const { return driver_ == Driver::Uln2003; }
    // Packets carry the direction in bit 0 of word 1: joined moves, and every ULN2003 move.
    bool packed_dir() const { return joined_ || uln(); }
    void load_a4988();
    void unload_a4988();
    void load_uln();
    void unload_uln();
    void set_coils(bool on);  // ULN2003: connect IN1-IN4 to PIO, or hold them low
    void set_enable(bool on); // A4988: EN, if it has one
    void sync_coil_phase();   // ULN2003: point the coil pattern at position_

    static PioBatchStepper* instance_;
    PIO pio_ = pio0, counter_pio_ = pio1;  // ULN2003: the counter is on pio0 too
    uint sm_ = 0, counter_sm_ = 0, offset_ = 0, before_offset_ = 0, joined_offset_ = 0, fast_offset_ = 0;
    uint counter_offset_ = 0, uln_offset_ = 0;
    Driver driver_ = Driver::A4988;
    AxisConfig axis_ = machine::default_a4988();  // pins of the loaded driver
    bool half_step_ = true;
    int dma_ = -1;
    uint32_t clock_hz_, high_delay_;
    uint32_t fixed_cycles_;  // step period minus the low delay
    PulseProgram program_ = PulseProgram::WaitAfter;
    Profile profile_{};
    uint32_t overhead_;      // extra cycles per packet
    Planner planner_;
    PathPlanner path_;
    repeating_timer_t timer_{}, core1_timer_{};
    // Only changed on core 0, with the lock, while nothing is moving.
    bool two_cores_ = false;

    Words ring_[kRingSize]{};
    Planner::Mark marks_[kRingSize]{};  // A2: the planner just before each packet
    PathPlanner::Mark joined_marks_[kRingSize]{};
    uint32_t head_ = 0, tail_ = 0, dma_packets_ = 0;  // head/tail run freely
    uint64_t queued_cycles_ = 0, queue_target_cycles_ = 0;
    uint64_t committed_cycles_ = 0;  // A2: all motion sent to DMA in this move
    bool merged_ = false;            // this move uses A2

    bool joined_ = false;
    bool segment_running_ = false;
    uint64_t first_waiting_us_ = 0;  // when a move arrived and none were waiting
    bool prefilling_ = false;        // plan the first queue before any output
    MoveResult stop_reason_ = MoveResult::Stopped;
    uint32_t segments_ = 0;
    uint64_t planned_before_ = 0, elapsed_before_ = 0;  // earlier segments: cycles, us

    // Each change of direction sent to DMA, so counted edges can be turned into a
    // position. There can't be more waiting than packets in DMA and PIO (about 9).
    struct Turn { uint32_t edges; int64_t position; int direction; };
    static constexpr uint32_t kTurns = 32;
    Turn turns_[kTurns]{};
    uint32_t turn_count_ = 0, sent_steps_ = 0;
    int64_t sent_position_ = 0;

    bool enabled_ = false, dry_run_ = false, moving_ = false;
    bool stop_requested_ = false, stall_armed_ = false, drain_check_ = false;
    bool finished_event_ = false, position_certain_ = true;
    int direction_ = 1;
    int64_t position_ = 0, position_before_dry_ = 0;
    uint32_t start_edges_ = 0, emitted_ = 0, planned_packets_ = 0;
    uint64_t start_us_ = 0, elapsed_us_ = 0;
    MoveResult result_ = MoveResult::None;
};
