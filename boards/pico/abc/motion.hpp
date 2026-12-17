#pragma once
// The packing versions compared by the benchmark. Look-ahead and A2 are shared with
// the motor firmware, in ../motion.
#include <cstdint>

#include "a2_packer.hpp"
#include "path.hpp"

// B and C: step i is at t0 + gap*i + add*i*(i-1)/2.
struct QuadPacket { double t0, gap, add; uint32_t count; int dir; };

// The same thing in 32.32 fixed point, as used by the step interrupt and by C.
struct StepRun {
    uint64_t time, gap;  // time wraps at 2^32 cycles
    int64_t add;
    uint32_t count, dir;
};
StepRun to_run(const QuadPacket& packet);

// D: the same packet idea as Klipper, in whole cycles. The first step is `interval`
// after the previous step, then: time += interval; interval += add.
struct IntPacket {
    uint32_t interval;
    int16_t add;
    uint16_t count;
    uint32_t dir;
};

class Packer {
public:
    static constexpr uint32_t kTimes = 1024;  // D: step times compressed together

    void begin(const Move* moves, uint32_t count, uint32_t total, const MotionConfig& config,
               uint32_t packet_overhead);
    // A and A2: take spans from a queue instead. Check ready() before each packet.
    void begin(SpanQueue& queue, const MotionConfig& config, uint32_t packet_overhead);
    bool ready() const { return !queue_ || queue_->ready(A2Packer::kSpansNeeded); }
    bool next_linear(LinearPacket& out);
    bool next_quad(QuadPacket& out);
    // A2: like next_linear, but a packet can continue into later moves.
    bool next_merged(LinearPacket& out);
    // D: compresses a list of step times, whichever moves they came from. Like
    // Klipper, steps may be early (up to the tolerance or half a gap), never late.
    bool next_int(IntPacket& out);
    double last_time() const { return last_; }  // scheduled time of the newest step
    uint32_t clamped() const { return clamped_; }  // steps delayed to keep min_gap
    const MotionSource& source() const { return source_; }

private:
    void reset(const MotionConfig& config, uint32_t packet_overhead);
    bool load();
    uint32_t first_guess() const;
    void catch_up(LinearPacket& out);
    void load_times();
    struct Reach {
        uint32_t count;     // steps that fit
        int32_t interval;   // the largest interval that fits them
        int side;           // add must be larger (1) or smaller (-1) to go further
        double limit;       // bound on add, from the two steps that conflict
    };
    Reach reach(int32_t add, uint32_t n) const;

    MotionSource source_;
    SpanQueue* queue_ = nullptr;
    Span span_{};
    uint32_t index_ = 0, guess_ = 1, clamped_ = 0, overhead_ = 0, max_count_ = 512;
    bool half_gap_limit_ = true;
    double tolerance_ = 0, min_gap_ = 0, last_ = 0;
    bool any_ = false;
    A2Packer a2_;  // has its own span, so never mix A2 with the others in one run

    // D: times (low 32 bits of the cycle count), all in one direction.
    uint32_t times_[2 * kTimes];
    uint32_t times_start_ = 0, times_count_ = 0;
    int times_dir_ = 1;
};
