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
    // Several axes: path length and corners use weight[i] * microsteps of axis i, so axes
    // with different microsteps per mm still get the right speed and corners. Speeds and
    // accel are then in those weighted units (with weight 1, the axis's own microsteps).
    float weight[4] = {1, 1, 1, 1};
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

// ---- Planning a path, then turning it into steps ----
//
// LookAhead plans the speed along the path, once for all the axes. AxisSteps turns the
// planned moves into one axis's steps. Each axis has its own, so they can run on
// different cores. They all use the same planned times, so the axes stay together.

struct PathConstants {
    double clock = 0, accel = 0;  // accel is per cycle squared
    float accel_f = 0, accel2_f = 0, half_inverse = 0;
    void set(const MotionConfig& config);
};

struct ShortPhase { float v0, v1, length, duration; };

// A move whose speeds are fixed. It can speed up, hold its speed, and then slow down.
struct PlannedMove {
    float length;                // along the path
    float entry2, speed2, end2;  // squared path speeds: at the start, the limit, at the end
    // Short moves use these floats. For long ones, AxisSteps works them out in doubles.
    bool is_short;
    int8_t first_phase, last_phase;
    ShortPhase phases[3];

    // Needs the length and speeds to be set. Fills in the rest.
    void plan(const PathConstants& constants);
};

// Fixed point for times and positions. Whole numbers are fast, and their rounding
// errors stay tiny.
constexpr int kTimeBits = 6, kPositionBits = 31;
constexpr double kTimeUnit = 1 << kTimeBits;

// Adds a move of d microsteps to a position. It splits d into whole and fractional
// parts, so the conversion is quick and exact enough.
inline int64_t add_distance(int64_t x, float d) {
    constexpr int64_t kOne = int64_t(1) << kPositionBits;
    const int32_t whole = static_cast<int32_t>(d);
    return x + whole * kOne + static_cast<int32_t>((d - static_cast<float>(whole)) * float(kOne));
}
// A step happens halfway between two microstep positions.
inline int64_t nearest_step(int64_t x) {
    return (x + (int64_t(1) << (kPositionBits - 1))) >> kPositionBits;
}

// Turns planned moves into spans of steps for one axis.
class AxisSteps {
public:
    void reset(const PathConstants& constants);  // also sets the time to 0
    void clear();                                // back to position 0, with no move
    // The move must stay in memory until next() returns false. d is this axis's part of
    // it, in microsteps. start is when it begins, in units of 1/64 cycle. skip leaves
    // out that many of this axis's first steps, if they have already been used.
    void start(const PlannedMove& move, float d, int64_t start, uint32_t skip = 0);
    bool next(Span& out);  // false at the end of the move

    int64_t time() const { return time_; }  // the end of the newest phase used
    void set_time(int64_t time) { time_ = time; }
    int64_t x() const { return x_; }                // where the move ends, in fixed point
    int64_t position() const { return position_; }  // and in whole microsteps
    void set_position(int64_t x, int64_t position) { x_ = x; position_ = position; }
    uint32_t used() const { return used_; }  // steps in this move, including skipped ones

private:
    bool next_short(Span& out);
    bool next_long(Span& out);

    PathConstants constants_;
    const PlannedMove* move_ = nullptr;
    int64_t time_ = 0, x_ = 0, position_ = 0;

    struct Phase { double v0, v1, accel, length, duration; } phases_[3];
    int phase_ = 3, last_phase_ = 2;
    float phase_start_f_ = 0, s_first_f_ = 0, ds_f_ = 0, per_step_ = 0;  // per_step_ = 1 / ds
    double phase_start_ = 0, s_first_ = 0, ds_ = 0;
    uint32_t steps_ = 0, used_ = 0;
    int dir_ = 1;
};

// How long a planned move takes, rounded the same way as in AxisSteps.
int64_t move_duration(const PlannedMove& move, const PathConstants& constants);

// Where a planned move has got to after `time` (in units of 1/64 cycle).
struct PathState {
    double distance, speed2;
    int phase;  // 0 = speeding up, 1 = constant speed, 2 = slowing down
};
PathState path_state(const PlannedMove& move, const PathConstants& constants, int64_t time);

template <int N> struct PathMove { float d[N]; float speed; };  // microsteps, microsteps/s
template <int N> struct MoveType { using type = PathMove<N>; };
template <> struct MoveType<2> { using type = Move; };
template <int N> inline float axis_part(const PathMove<N>& move, int axis) { return move.d[axis]; }
inline float axis_part(const Move& move, int axis) { return axis ? move.dy : move.dx; }

// Plans path speed for N axes. The end of the known window is always planned as a stop,
// so it can stop if no more moves come. With begin(), the result depends only on the
// moves, never on when it is called. With begin_live(), moves can be added as it runs,
// so it depends on when they arrive.
template <int N>
class LookAhead {
public:
    using MoveN = typename MoveType<N>::type;
    static constexpr uint32_t kWindow = 256;  // moves considered together
    static constexpr uint32_t kGroup = 64;    // moves finalized per pass

    // Runs moves[0..count) in a loop until `total` moves have been planned.
    void begin(const MoveN* moves, uint32_t count, uint32_t total, const MotionConfig& config);
    // Live moves. Each is only fixed when next() needs it, so later moves can still join.
    void begin_live(const MotionConfig& config);
    bool add(const MoveN& move);  // false if the window is full
    uint32_t waiting() const { return size_; }  // moves that are not fixed yet
    void clear();

    // Fixes the next move. False once every move so far has been planned, ending in a stop.
    bool next(PlannedMove& plan, float (&d)[N]);
    // Takes the next move without planning it, for Stop.
    bool take(float& length, float (&d)[N]);

    uint32_t moves_done() const { return done_; }
    const PathConstants& constants() const { return constants_; }

private:
    struct Block {
        float length, u[N], d[N], speed2;
        float max_entry2, entry2;  // squared path speeds
    };
    Block& block(uint32_t i) { return blocks_[(first_ + i) % kWindow]; }
    void reset(const MotionConfig& config);
    void append(const MoveN& move);
    void plan_window();
    void refill();
    void drop_first();

    const MoveN* moves_ = nullptr;
    uint32_t count_ = 0, total_ = 0, loaded_ = 0, done_ = 0;
    PathConstants constants_;
    float corner_ = 0;
    float weight_[N]{};
    Block blocks_[kWindow];
    uint32_t first_ = 0, size_ = 0, ready_ = 0;
    uint32_t known_ = 0;  // blocks at the front that were in the last backward pass
    bool live_ = false, have_previous_ = false;
    float prev_u_[N]{}, prev_speed2_ = 0;
    float entry2_ = 0;  // fixed speed at the start of the next block
};

// Look-ahead for X/Y paths, with steps for X only.
class MotionSource {
public:
    static constexpr uint32_t kWindow = LookAhead<2>::kWindow;

    void begin(const Move* moves, uint32_t count, uint32_t total, const MotionConfig& config);
    bool next(Span& out);  // false once every move so far has been planned, ending in a stop

    // See LookAhead.
    void begin_live(const MotionConfig& config);
    bool add(const Move& move) { return look_.add(move); }
    uint32_t waiting() const { return look_.waiting(); }
    // Both need next() to have returned false, or clear() to have been called.
    void restart_clock() { steps_.set_time(0); }
    void clear();  // drop every move, even one that is partly planned

    double end_time() const { return static_cast<double>(steps_.time()) / kTimeUnit; }
    uint32_t moves_done() const { return look_.moves_done(); }

private:
    LookAhead<2> look_;
    AxisSteps steps_;
    PlannedMove plan_{};
    bool moving_ = false;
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
