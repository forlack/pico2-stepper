#pragma once
// Shared motion code for the A/B/C benchmark. No hardware code, so it also runs
// on a PC. Inputs are microsteps and seconds. Times are in clock cycles.
#include <atomic>
#include <cstdint>

struct Move { float dx, dy, speed; };  // relative microsteps, microsteps/s

struct MotionConfig {
    double clock_hz = 150e6;
    double accel = 240000;        // microsteps/s^2
    double corner_speed = 400;    // speed through a 90 degree corner (like Klipper's)
    double tolerance = 300;       // largest timing error from packing, in cycles
    double min_gap = 900;         // shortest time between steps, in cycles
    uint32_t max_count = 512;     // most steps in one packet
    double max_packet_time = 1.5e6;  // A2: do not extend a packet past this (10 ms, as in the motor firmware)
    bool half_gap_limit = true;   // also keep errors under half the step spacing
};

// X steps inside one stretch of constant acceleration along the path.
struct Span {
    uint32_t count;
    int dir;               // 1 or -1
    float step_time;       // cycles per step at constant speed, otherwise 0
    bool fast;             // which half of the union is used
    union {
        struct {
            double t0, v0, accel;  // start time, path speed and acceleration, per cycle
            double s0, ds;         // path distance to the first step, then between steps
        };
        // Fast version for short stretches, where 32-bit floats are accurate enough.
        // Slowing down is worked out backwards from the end. Working forwards would
        // subtract nearly equal numbers close to a stop, and lose accuracy.
        struct {
            double from;           // time at the start, or at the end when slowing down
            float sign, v, v2, a2, first, spacing;
            int64_t from_cycles;   // `from` as a whole number, for A2
        };
    };

    double time(uint32_t i) const { return fast ? from + offset(i) : exact_time(i); }
    float offset(uint32_t i) const {  // fast version only: time since `from`
        const float s = first + static_cast<float>(i) * spacing;
        if (step_time > 0) return s;  // already in cycles
        if (s <= 0) return 0;
        return sign * (2 * s / (v + __builtin_sqrtf(v2 + a2 * s)));
    }
    double exact_time(uint32_t i) const;
};

// Look-ahead planner. It plans X/Y path speed and outputs X steps. The end of the
// known window is always planned as a stop, so it can stop if no more moves come.
// The result depends only on the moves, never on when it is called.
class MotionSource {
public:
    static constexpr uint32_t kWindow = 256;  // moves considered together
    static constexpr uint32_t kGroup = 64;    // moves finalized per pass

    // Runs moves[0..count) in a loop until `total` moves have been planned.
    void begin(const Move* moves, uint32_t count, uint32_t total, const MotionConfig& config);
    bool next(Span& out);
    double end_time() const { return static_cast<double>(time_) / kTimeUnit; }
    uint32_t moves_done() const { return done_; }

private:
    struct Block {
        float length, ux, uy, dx, speed2;
        float max_entry2, entry2;  // squared path speeds
    };
    Block& block(uint32_t i) { return blocks_[(first_ + i) % kWindow]; }
    void refill();
    bool start_block();
    bool plan_short(const Block& b, float end2);  // false if a phase lasts too long
    void plan_long(const Block& b, double entry2, double end2);
    bool next_short(Span& out);
    bool next_long(Span& out);

    const Move* moves_ = nullptr;
    uint32_t count_ = 0, total_ = 0, loaded_ = 0, done_ = 0;
    double accel_ = 0, clock_ = 0;
    float accel_f_ = 0, accel2_f_ = 0, half_inverse_ = 0, corner_ = 0;
    Block blocks_[kWindow];
    uint32_t first_ = 0, size_ = 0, ready_ = 0;
    bool have_previous_ = false;
    float prev_ux_ = 0, prev_uy_ = 0, prev_speed2_ = 0;
    float entry2_ = 0;  // fixed speed at the start of the next block

    // Fixed point. Whole numbers are fast, and their rounding errors stay tiny.
    static constexpr int kTimeBits = 6, kPositionBits = 31;
    static constexpr double kTimeUnit = 1 << kTimeBits;
    // Limits for float math: 100 ms, so a phase's time still fits in 32 bits.
    static constexpr float kShortLength = 256, kShortTime = 1.5e7f;
    int64_t time_ = 0;      // cycles
    int64_t x_ = 0;         // microsteps
    int64_t position_ = 0;  // whole microsteps

    // Short moves use floats, and long ones use doubles. Both have three phases:
    // speeding up, constant speed and slowing down.
    struct ShortPhase { float v0, v1, length, duration; } short_phases_[3];
    struct Phase { double v0, v1, accel, length, duration; } phases_[3];
    bool short_ = false;
    int phase_ = 3, last_phase_ = 2;
    float phase_start_f_ = 0, s_first_f_ = 0, ds_f_ = 0, per_step_ = 0;  // per_step_ = 1 / ds
    double phase_start_ = 0, s_first_ = 0, ds_ = 0;
    uint32_t steps_ = 0, used_ = 0;
    int dir_ = 1;
};

// Passes spans from look-ahead on one core to packing on the other. Each index has
// only one writer, so it needs no locks.
class SpanQueue {
public:
    static constexpr uint32_t kSize = 512;  // power of two

    void begin(Span* slots) {  // only when neither side is using it
        slots_ = slots;
        head_.store(0, std::memory_order_relaxed);
        tail_.store(0, std::memory_order_relaxed);
        done_.store(false, std::memory_order_release);
    }
    // Look-ahead side: fills the queue. Returns false once there is nothing left to add.
    bool feed(MotionSource& source);

    // Packing side. Once this is true, the next packet can be packed without
    // waiting, and it will be the same packet however far ahead look-ahead is.
    bool ready(uint32_t spans) const {
        return done_.load(std::memory_order_acquire) ||
               head_.load(std::memory_order_acquire) - tail_.load(std::memory_order_relaxed) >= spans;
    }
    bool pop(Span& out) {
        const uint32_t tail = tail_.load(std::memory_order_relaxed);
        if (tail == head_.load(std::memory_order_acquire)) return false;
        out = slots_[tail % kSize];
        tail_.store(tail + 1, std::memory_order_release);
        return true;
    }

private:
    Span* slots_ = nullptr;
    std::atomic<uint32_t> head_{0}, tail_{0};
    std::atomic<bool> done_{false};
};

// A: evenly spaced steps. The first comes one period (plus overhead) after the last step.
struct LinearPacket { uint32_t count, period; int dir; };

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
    static constexpr uint32_t kMaxSpans = 128;  // A2: most new spans in one packet
    // A or A2 packets can take one more span at the start, and one that doesn't fit.
    static constexpr uint32_t kSpansNeeded = kMaxSpans + 2;
    static_assert(kSpansNeeded < SpanQueue::kSize / 2);

    void begin(const Move* moves, uint32_t count, uint32_t total, const MotionConfig& config,
               uint32_t packet_overhead);
    // A and A2: take spans from a queue instead. Check ready() before each packet.
    void begin(SpanQueue& queue, const MotionConfig& config, uint32_t packet_overhead);
    bool ready() const { return !queue_ || queue_->ready(kSpansNeeded); }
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
    int64_t next_time();             // A2: time of the next step, worked out only once
    void advance(uint32_t n) { index_ += n; have_next_time_ = false; }
    int32_t error_limit(int32_t gap) const;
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
    double tolerance_ = 0, min_gap_ = 0, last_ = 0, max_packet_time_ = 0;
    int64_t next_time_ = 0, when_ = 0;  // A2: whole cycles. when_ is the same as last_
    int32_t limit_ = 0, min_period_ = 0, longest_ = 0;
    bool any_ = false, have_next_time_ = false;

    // D: times (low 32 bits of the cycle count), all in one direction.
    uint32_t times_[2 * kTimes];
    uint32_t times_start_ = 0, times_count_ = 0;
    int times_dir_ = 1;
};
