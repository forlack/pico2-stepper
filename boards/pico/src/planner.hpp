#pragma once
#include <cstdint>

#include "merged_packer.hpp"

// All distances are microsteps and all speeds are microsteps per second.
struct MotionParams {
    double speed = 6000;        // 1500 full steps/s at 1/4 stepping
    double accel = 8000;        // microsteps/s^2. 0 = constant speed, no ramp
    double start_speed = 80;    // first and last speed of a ramp
    uint32_t batch_us = 2000;   // target duration of one packet
    uint32_t max_batch_steps = 0;  // benchmark only: limit steps per packet. 0 = off
    bool merged = true;         // A2 packing (the default). Uses limit_us instead of batch_us
    double limit_us = 10;       // A2: how early or late a step may be
};

// Hardware-independent trapezoid planner. Produces one packet at a time.
// Normal packets suit a pulse generator that waits after each step. A2 packets
// need one that waits before each step, with the same overhead per packet.
class Planner {
public:
    // overhead_cycles: fixed extra time the pulse generator adds per packet.
    Planner(uint32_t clock_hz, uint32_t overhead_cycles, uint32_t min_period_cycles)
        : clock_hz_(clock_hz), overhead_(overhead_cycles), min_period_(min_period_cycles),
          merged_(clock_hz, overhead_cycles) {}

    void set_min_period(uint32_t cycles) { min_period_ = cycles; }
    // The pulse generator can change between moves (A4988 or ULN2003 programs).
    void set_overhead(uint32_t cycles) { overhead_ = cycles; merged_.set_overhead(cycles); }
    void begin(uint32_t steps, const MotionParams& params);
    bool next(Packet& out);    // false once the move is fully planned
    void decelerate_to_stop(); // shorten the move to its braking distance
    void cancel() { remaining_ = 0; }

    // A2 only. See MergedPacker::Mark.
    struct Mark {
        MergedPacker::Mark packer;
        uint32_t remaining, planned;
        uint64_t cycles;
    };
    Mark mark() const { return {merged_.mark(), remaining_, planned_, cycles_}; }
    void rewind(const Mark& mark);

    bool done() const { return remaining_ == 0; }
    double speed() const { return v_; }
    uint32_t planned_steps() const { return planned_; }
    uint64_t planned_cycles() const { return cycles_; }
    uint32_t late_steps() const { return p_.merged ? merged_.late_steps() : 0; }

private:
    void next_batch(Packet& out);

    uint32_t clock_hz_, overhead_, min_period_;
    MotionParams p_{};
    uint32_t remaining_ = 0, planned_ = 0;
    uint64_t cycles_ = 0;
    double v_ = 0;
    double carry_ = 0;  // cycles lost to rounding, repaid in the next packet
    MergedPacker merged_;
};
