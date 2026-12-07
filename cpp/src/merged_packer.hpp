#pragma once
#include <cstdint>

// A run of evenly spaced steps.
struct Packet {
    uint32_t count;
    uint32_t period_cycles;
};

// A2 packing for one move. Each packet covers as many steps as it can while
// keeping every step within a timing limit, so packets can cross from a ramp
// into constant speed. Ported from cpp/abc (Packer::next_merged).
//
// Step i (0 = first) is due when the ideal motion reaches position i + 0.5.
// The pulse generator must wait BEFORE each step: step k of a packet (1 = first)
// comes overhead + k * period cycles after the last step of the packet before.
class MergedPacker {
public:
    static constexpr double kMaxPacketSeconds = 0.010;  // one gap can still be longer

    MergedPacker(uint32_t clock_hz, uint32_t overhead_cycles)
        : clock_(clock_hz), overhead_(overhead_cycles) {}

    void set_overhead(uint32_t cycles) { overhead_ = cycles; }  // only between moves
    // accel 0 = constant speed. start_speed must not be above speed.
    void begin(uint32_t steps, double start_speed, double speed, double accel,
               double limit_us, uint32_t min_period_cycles);
    void next(Packet& out);         // only call while there are steps left
    // Where packing has got to. rewind() takes back every packet made since mark(),
    // but only if decelerate_to_stop() has not been called in between.
    struct Mark {
        uint32_t index, late;
        double last, last_ideal;
    };
    Mark mark() const { return {index_, late_, last_, last_ideal_}; }
    void rewind(const Mark& mark);
    uint32_t decelerate_to_stop();  // replans from the newest packed step. Returns the steps left

    double speed() const;  // ideal speed at the newest packed step
    uint32_t late_steps() const { return late_; }  // steps that could not meet the limit

private:
    // Constant acceleration from x0 to x1. Positions are microsteps.
    struct Phase {
        double x0, x1, v0, v1, accel;
        double t0, t1;  // cycles
        uint32_t end;   // first step after this phase
    };
    void add_phase(double length, double v1, double accel);
    const Phase& phase_at(double x) const;
    double time_at(const Phase& phase, double x) const;
    double step_time(uint32_t i) const { return time_at(phases_[phase_], i + 0.5); }
    int32_t error_limit(int32_t gap) const;
    void catch_up(Packet& out);

    double clock_;
    uint32_t overhead_;
    int32_t limit_ = 0, min_period_ = 0;
    double start_speed_ = 0, accel_ = 0;

    Phase phases_[3]{};
    uint32_t phase_count_ = 0, phase_ = 0;
    uint32_t total_ = 0, index_ = 0;  // steps in the move, and steps packed
    double last_ = 0;                 // scheduled time of the newest packed step
    double last_ideal_ = 0;           // and its ideal time
    uint32_t guess_ = 1, late_ = 0;
};
