#pragma once
// Joined moves for several axes that stay together. No hardware code.
//
//   LookAhead -> PathQueue (one copy of each planned move)
//                  -> for each axis: AxisReader -> A2Packer -> packet ring -> output
//
// Work is split into jobs: look-ahead, and packing for each axis. Any core can do any
// job, but a job's claim means only one core does it at a time. A free core packs for
// the axis with the least motion queued. Each packet only uses moves up to a fixed time
// ahead, so the packets don't depend on which core made them, or when.
//
// A segment is motion from rest to rest, and its clock starts at 0. Every axis's output
// must start at the same moment, and has to be kept supplied until it's done. An axis
// that has nothing to do gets short wait packets, so Stop can still change what's next.
#include <atomic>
#include <cstdint>

#include "a2_packer.hpp"
#include "path.hpp"

// The most axes, and planned moves kept. A small board builds with fewer, to save RAM:
// the ESP32 uses 3 axes and 256 moves (-DMOTION_AXES=3 -DMOTION_QUEUE=256), about 64 KB.
// (Not 2: LookAhead<2> is the one-motor X/Y planner, with its own move type.)
#ifndef MOTION_AXES
#define MOTION_AXES 4
#endif
#ifndef MOTION_QUEUE
#define MOTION_QUEUE 512
#endif
constexpr int kAxes = MOTION_AXES;
using AxisMove = PathMove<kAxes>;

// A planned move, with each axis's part of it. Times are in units of 1/64 cycle.
struct QueuedMove {
    PlannedMove plan;
    float d[kAxes];
    int64_t x[kAxes];    // where each axis is at the start, in fixed point
    int64_t start, end;
};

// Planned moves, written by whoever has the look-ahead claim and read by every axis.
class PathQueue {
public:
    static constexpr uint32_t kSize = MOTION_QUEUE;  // power of two

    void begin() {  // only when nothing is using it
        head_.store(0, std::memory_order_relaxed);
        done_.store(false, std::memory_order_release);
    }
    uint32_t head() const { return head_.load(std::memory_order_acquire); }
    bool done() const { return done_.load(std::memory_order_acquire); }  // no more to come
    const QueuedMove& operator[](uint32_t i) const { return moves_[i % kSize]; }

    QueuedMove& slot(uint32_t i) { return moves_[i % kSize]; }
    void set_head(uint32_t head) { head_.store(head, std::memory_order_release); }
    void set_done(bool done) { done_.store(done, std::memory_order_release); }

private:
    QueuedMove moves_[kSize];
    std::atomic<uint32_t> head_{0};
    std::atomic<bool> done_{false};
};

// Reads the planned moves as spans of steps for one axis.
class AxisReader {
public:
    static constexpr uint32_t kMaxMoves = 128;  // most new moves used for one packet

    // Where to carry on from: a move, and how many of this axis's steps in it are used.
    struct Place { uint32_t move, used; };

    void begin(const PathQueue& queue, int axis, const PathConstants& constants);
    // Before each packet. Moves that start at or after `horizon` (in cycles) won't be used.
    void limit(int64_t horizon);
    bool next(Span& out);  // false at the limit, or if there are no more steps

    // The place now, if `index` steps of the newest span have been used and packets have
    // been made up to `when`. It never starts after `when`, even if the reader has
    // looked further ahead, because Stop can replace those moves. And it keeps up when
    // this axis isn't moving, or the moves since its last step could never be dropped.
    Place place(uint32_t index, int64_t when);
    void restore(const Place& place);

    // After next() returns false: there are no steps left before this time, in cycles.
    int64_t quiet_until() const { return steps_.time() >> kTimeBits; }
    bool finished() const;  // it has read every move there will ever be
    uint32_t next_move() const { return next_; }

private:
    const PathQueue* queue_ = nullptr;
    int axis_ = 0;
    AxisSteps steps_;
    bool moving_ = false;
    uint32_t next_ = 0;     // the next move to read
    uint32_t stop_at_ = 0;  // the limit, as a move
    int64_t horizon_ = 0;
    Place span_{};          // where the newest span came from
    uint32_t span_count_ = 0;  // its steps, or 0 if they have all been used
    Place done_{};          // every step before this has been used
    uint32_t skip_ = 0;     // after restore()
};

class MultiAxis {
public:
    static constexpr uint32_t kRing = 128;              // packets for each axis. Power of two
    static constexpr double kHorizonSeconds = 0.012;    // how far ahead a packet can look
    static constexpr double kWaitSeconds = 0.010;       // the longest wait packet
    static constexpr uint32_t kBatch = 4;               // most packets in one job

    // count = 0 means wait for `period` cycles without stepping.
    struct Packet {
        uint32_t count, period;
        bool forward;
        // Just before this packet, so Stop can take it back.
        AxisReader::Place place;
        int64_t when, last_ideal;  // `when` is its start time, in cycles
        int64_t position;
        uint32_t late;
    };

    MultiAxis(int axes, uint32_t packet_overhead) : axes_(axes), overhead_(packet_overhead) {}

    // ---- These need every other core to be doing nothing here ----

    void begin(const AxisMove* moves, uint32_t count, uint32_t total, const MotionConfig& config);
    void begin_live(const MotionConfig& config);
    void start_segment();  // live only: starts a new clock. Every axis must be done
    // Pack this far past the time set by set_played().
    void set_queue(int64_t cycles) { queue_cycles_ = cycles; }

    // ---- Live moves. Any core ----

    bool add(const AxisMove& move);  // false if there's no room, or after finish() or stop()
    void finish();
    bool finished() const { return finished_.load(); }
    uint32_t waiting();  // moves that aren't fixed yet

    // ---- Jobs. Any core ----

    // Does the most useful job that no other core is doing. False if there's nothing to
    // do. `only` can limit it: bit i allows axis i, and bit kAxes allows look-ahead.
    static constexpr uint32_t kAnyJob = (1u << (kAxes + 1)) - 1, kLookAheadJob = 1u << kAxes;
    bool work(uint32_t only = kAnyJob);
    void set_played(int64_t cycles);  // how much of the segment has been output

    // ---- Output. One core (or lock) at a time for each axis ----

    // The next packet to send, or nullptr. Call sent() once it has gone to the hardware.
    const Packet* next_to_send(int axis) const;
    void sent(int axis);
    // True once every packet has been sent, and there will be no more.
    bool axis_done(int axis) const;
    bool segment_done() const;

    // ---- Stopping. The caller must also stop packets being sent ----

    // Every core's jobs must finish before stop() can go on, so a core must never call
    // this in the middle of a job. Takes back every unsent packet, then makes every axis
    // brake together along the path. It starts from a time just after everything that
    // has been sent. Only call it once for each begin().
    void stop();
    void cancel();  // drops everything at once, for Abort and errors

    int axes() const { return axes_; }
    int64_t position(int axis) const { return axes_list_[axis].position; }  // newest packed
    int64_t packed_until(int axis) const { return axes_list_[axis].packer.when(); }
    uint32_t late_steps(int axis) const { return axes_list_[axis].packer.late(); }
    int64_t stop_time() const { return stop_time_; }  // when the last stop() braked, in cycles

private:
    // Times are shared between cores in units of 1,024 cycles, so they fit in 32 bits.
    static constexpr int kSharedBits = 10;

    struct Axis {
        AxisReader reader;
        A2Packer packer;
        Packet ring[kRing];
        std::atomic<uint32_t> head{0}, tail{0};
        std::atomic<bool> done{false};           // no more packets to make
        std::atomic<bool> claimed{false};
        std::atomic<uint32_t> packed{0};         // shared time
        std::atomic<uint32_t> read{0};           // the next move to read
        std::atomic<uint32_t> keep{0};           // the oldest move it could need again
        int64_t position = 0;
    };

    void reset(const MotionConfig& config);
    void reset_segment();
    bool can_look_ahead() const;
    bool look_ahead();
    bool plan_move(QueuedMove& move);
    // can_pack() for an axis that another core may be using, so it can be out of date.
    bool might_pack(const Axis& axis) const;
    bool can_pack(const Axis& axis) const;
    bool pack(Axis& axis);
    bool pack_one(Axis& axis);
    void publish(Axis& axis);
    void claim_all();
    void release_all();
    bool brake(QueuedMove& move);
    void finish_move(QueuedMove& move);
    static bool try_claim(std::atomic<bool>& claim) {
        return !claim.load(std::memory_order_relaxed) && !claim.exchange(true, std::memory_order_acquire);
    }
    static void release(std::atomic<bool>& claim) { claim.store(false, std::memory_order_release); }

    int axes_;
    uint32_t overhead_;
    MotionConfig config_{};
    LookAhead<kAxes> look_;
    PathQueue queue_;
    Axis axes_list_[kAxes];
    int64_t path_time_ = 0;       // the end of the newest planned move
    int64_t path_x_[kAxes]{};     // and where each axis is then
    int64_t horizon_cycles_ = 0, wait_cycles_ = 0, queue_cycles_ = INT64_MAX / 4;
    int64_t stop_time_ = 0;
    bool live_ = false;
    enum class Stopping { No, AtTime, Braking, Stopped } stopping_ = Stopping::No;
    // At the start of the next move. In floats, rounding would add up over many moves.
    double brake_speed2_ = 0;
    std::atomic<bool> look_claimed_{false};
    std::atomic<bool> finished_{true}, paused_{true};
    std::atomic<uint32_t> planned_{0}, played_{0};  // shared times
};
