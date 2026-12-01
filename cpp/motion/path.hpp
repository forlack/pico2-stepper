#pragma once
// Look-ahead, shared by the motor firmware and the benchmark. No hardware code, so it
// also runs on a PC. Inputs are microsteps and seconds. Times are in clock cycles.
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
    double max_packet_time = 1.5e6;  // A2: do not extend a packet past this (10 ms)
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
    double speed(uint32_t i) const;  // X steps per cycle at step i
};

// Look-ahead planner. It plans X/Y path speed and outputs X steps. The end of the
// known window is always planned as a stop, so it can stop if no more moves come.
// With begin(), the result depends only on the moves, never on when it is called.
// With begin_live(), moves can be added as it runs, so it depends on when they arrive.
class MotionSource {
public:
    static constexpr uint32_t kWindow = 256;  // moves considered together
    static constexpr uint32_t kGroup = 64;    // moves finalized per pass

    // Runs moves[0..count) in a loop until `total` moves have been planned.
    void begin(const Move* moves, uint32_t count, uint32_t total, const MotionConfig& config);
    bool next(Span& out);  // false once every move so far has been planned, ending in a stop

    // Live moves. Each is only fixed when next() needs it, so later moves can still join.
    void begin_live(const MotionConfig& config);
    bool add(const Move& move);  // false if the window is full
    uint32_t waiting() const { return size_; }  // moves that are not fixed yet
    // Both need next() to have returned false, or clear() to have been called.
    void restart_clock() { time_ = 0; }
    void clear();  // drop every move, even one that is partly planned

    double end_time() const { return static_cast<double>(time_) / kTimeUnit; }
    uint32_t moves_done() const { return done_; }

private:
    struct Block {
        float length, ux, uy, dx, speed2;
        float max_entry2, entry2;  // squared path speeds
    };
    Block& block(uint32_t i) { return blocks_[(first_ + i) % kWindow]; }
    void reset(const MotionConfig& config);
    void append(const Move& move);
    void plan_window();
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
    uint32_t known_ = 0;  // blocks at the front that were in the last backward pass
    bool live_ = false, have_previous_ = false;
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
    float length_ = 0;  // of the whole move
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
    bool feed_one(MotionSource& source);  // the same, but one span. The queue must not be full

    uint32_t size() const {
        return head_.load(std::memory_order_acquire) - tail_.load(std::memory_order_acquire);
    }
    bool done() const { return done_.load(std::memory_order_acquire); }  // nothing more to add

    // Packing side. Once this is true, the next packet can be packed without
    // waiting, and it will be the same packet however far ahead look-ahead is.
    bool ready(uint32_t spans) const {
        return done_.load(std::memory_order_acquire) ||
               head_.load(std::memory_order_acquire) - tail_.load(std::memory_order_relaxed) >= spans;
    }
    bool next(Span& out) {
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
