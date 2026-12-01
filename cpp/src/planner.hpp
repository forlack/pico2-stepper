#pragma once
#include <cstdint>

// All distances are microsteps and all speeds are microsteps per second.
struct MotionParams {
    double speed = 6000;        // 1500 full steps/s at 1/4 stepping
    double accel = 8000;        // microsteps/s^2. 0 = constant speed, no ramp
    double start_speed = 80;    // first and last speed of a ramp
    uint32_t batch_us = 2000;   // target duration of one packet
    uint32_t max_batch_steps = 0;  // benchmark only: limit steps per packet. 0 = off
};

// A run of evenly spaced steps.
struct Packet {
    uint32_t count;
    uint32_t period_cycles;
};

// Hardware-independent trapezoid planner. Produces one packet at a time.
class Planner {
public:
    // overhead_cycles: fixed extra time the pulse generator adds per packet.
    Planner(uint32_t clock_hz, uint32_t overhead_cycles, uint32_t min_period_cycles)
        : clock_hz_(clock_hz), overhead_(overhead_cycles), min_period_(min_period_cycles) {}

    void set_min_period(uint32_t cycles) { min_period_ = cycles; }
    void begin(uint32_t steps, const MotionParams& params);
    bool next(Packet& out);    // false once the move is fully planned
    void decelerate_to_stop(); // shorten the move to its braking distance
    void cancel() { remaining_ = 0; }

    bool done() const { return remaining_ == 0; }
    double speed() const { return v_; }
    uint32_t planned_steps() const { return planned_; }
    uint64_t planned_cycles() const { return cycles_; }

private:
    uint32_t clock_hz_, overhead_, min_period_;
    MotionParams p_{};
    uint32_t remaining_ = 0, planned_ = 0;
    uint64_t cycles_ = 0;
    double v_ = 0;
    double carry_ = 0;  // cycles lost to rounding, repaid in the next packet
};
