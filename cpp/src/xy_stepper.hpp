#pragma once
// X/Y mode: two motors that move together along one path, for G-code.
// Each axis is a 28BYJ-48 on a ULN2003 (xy_uln) or a STEP/DIR driver (xy_step), on the
// pins in its AxisConfig. X runs on pio0 and Y on pio1.
//
//   moves -> MultiAxis (look-ahead, then A2 packing for each axis) -> word ring
//         -> DMA -> PIO, both started on the same clock cycle
//
// Moves are joined, as in the one-motor mode: the newest known move always ends in a
// stop, and a segment is motion from rest to rest. Everything runs on core 0: a 1 ms
// timer plans and packs, and DMA_IRQ_2 keeps DMA going. Stop takes back what hasn't gone
// to DMA (at most 5 ms is there) and brakes both axes along the path.
//
// The single-motor driver must have unloaded its PIO programs before start().
#include <cstdint>

#include "hardware/pio.h"
#include "machine.hpp"
#include "multi_axis.hpp"
#include "pico/time.h"
#include "pio_batch_stepper.hpp"  // MoveResult

struct XyStatus {
    bool enabled, dry_run, moving, position_certain, joined;
    int64_t position[2];  // X, Y: from steps counted on the PIO
    uint32_t free_moves, segments, late_steps;
    uint64_t elapsed_us;
    MoveResult result;
    uint32_t coils[2];  // ULN2003 axes: the real levels on IN1-IN4, IN1 = bit 0
};

class XyStepper {
public:
    static constexpr int kX = 0, kY = 1;
    static constexpr int32_t kMaxSteps = 1 << 23;  // per move and axis, exact as a float

    void init();  // once at startup: claims DMA channels and starts the timer
    const char* start(const Machine& m);  // loads the PIO programs, again if active
    const char* end();                    // unloads them. Driver off, not moving
    bool active() const { return active_; }

    const char* enable();  // these return nullptr on success, or an error
    const char* disable();
    const char* set_dry_run(bool on);
    const char* zero();

    // accel and corner speed are along the path, in weighted microsteps (X's own
    // microsteps, as X has weight 1). y_weight: X microsteps per Y microstep of travel.
    const char* begin_joined(double accel, double corner_speed, double y_weight, double limit_us,
                             uint32_t queue_us);
    struct Move { int32_t d[2]; double speed; };  // microsteps, weighted microsteps/s
    const char* add_joined(const Move* moves, uint32_t count);  // adds all or none
    const char* end_joined();
    bool joined_active();

    void stop(MoveResult reason = MoveResult::Stopped);  // brakes along the path
    void abort();  // both stop at once. The driver stays on

    XyStatus status();
    bool take_finished();  // true once after each set of joined moves ends

private:
    static constexpr uint32_t kWords = 512;  // per axis, power of two. 2 words a packet
    static constexpr uint32_t kMaxDmaWords = 64;
    static constexpr uint32_t kTurns = 64;

    struct Turn { uint32_t edges; int64_t position; int direction; };
    struct Axis {
        AxisConfig cfg;
        PIO pio;
        uint sm, counter_sm, offset, counter_offset;
        int dma;
        uint32_t words[kWords];
        volatile uint32_t head, tail, dma_words;
        int64_t committed;  // segment time, in cycles, at the end of the newest word sent
        uint32_t dir;       // a wait keeps the last direction
        bool drain_check, drained;
        // Each change of direction sent to DMA, to turn counted steps into a position.
        Turn turns[kTurns];
        uint32_t turn_count, sent_steps;
        int64_t sent_position;
        uint32_t start_count;
    };

    static bool timer_callback(repeating_timer_t* timer);
    static void dma_irq();
    void start_dma(Axis& a);
    void kick_dma(Axis& a);
    void tick();
    void start_segment();
    void start_output();
    void send(int i, int64_t now);
    void plan(int64_t now, uint32_t budget_cycles);
    bool all_sent(int i) const;
    bool check_output();  // false if it halted
    void reset_axis_sm(int i);
    void halt(MoveResult result);
    void finish(MoveResult result);
    uint32_t read_count(int i);
    int64_t progress(int i, uint32_t steps) const;
    bool stalled(int i) const;
    void clear_stall(int i);
    bool uln(int i) const { return axes_[i].cfg.type == AxisType::Uln2003; }
    void set_coils(int i, bool on);
    void sync_coil_phase(int i);
    void sync_coils();  // every ULN2003 axis
    void set_enable(bool on);
    uint32_t sm_mask(int i) const { return 1u << axes_[i].sm; }
    uint64_t played_cycles() const;

    static XyStepper* instance_;
    MultiAxis planner_{2, 7};  // both PIO programs have a 7-cycle packet overhead
    Axis axes_[2]{};
    repeating_timer_t timer_{};
    uint32_t clock_hz_ = 0, high_delay_ = 0;
    bool active_ = false;

    bool enabled_ = false, dry_run_ = false, moving_ = false, position_certain_ = true;
    bool segment_running_ = false, prefilling_ = false, stop_requested_ = false;
    bool finished_event_ = false;
    MoveResult stop_reason_ = MoveResult::Stopped, result_ = MoveResult::None;
    int64_t position_[2]{}, position_before_dry_[2]{};
    int64_t coil_phase_[2]{};  // added to a position to pick the coil pattern
    uint64_t start_us_ = 0, first_waiting_us_ = 0, elapsed_before_ = 0, elapsed_us_ = 0;
    int64_t queue_cycles_ = 0;
    uint32_t segments_ = 0;
};
