#pragma once
#include <atomic>
#include <cstdint>

#include "a2_packer.hpp"
#include "merged_packer.hpp"  // Packet
#include "path.hpp"

// Joined moves for one axis. No hardware code.
//
//   add() -> look-ahead -> span queue -> A2 packing -> next()
//
// Moves are whole microsteps. The newest known move always ends in a stop, so if moves
// stop arriving, the motor slows down and stops. Motion is made of segments. Each
// starts and ends at rest, and has its own clock, starting at 0 when output starts.
// Within a segment, moves can be added until look-ahead has fixed the last one.
//
// Two cores: one core calls feed_ahead(), and everything else needs a lock that keeps
// the other core out. add(), finish(), stop() and begin() must also be on the feeding
// core, with feed_ahead() unable to interrupt them. feed_ahead() doesn't take the lock,
// so it can run while the other core packs. Whatever touches look-ahead under the lock
// pauses it first.
class PathPlanner {
public:
    static constexpr uint32_t kMaxMoves = MotionSource::kWindow;
    static constexpr int32_t kMaxSteps = 16000000;  // per move, so a float holds it exactly
    // Keep this much motion planned past the newest packet, so packets aren't cut short.
    static constexpr double kSpareSeconds = 0.012;

    PathPlanner(uint32_t clock_hz, uint32_t overhead_cycles)
        : clock_(clock_hz), overhead_(overhead_cycles) {}

    void set_overhead(uint32_t cycles) { overhead_ = cycles; }  // only before begin()
    void begin(double accel, double limit_us, uint32_t min_period_cycles, bool two_cores = false);
    // False if the queue is full, the move is not valid, or after finish() or stop().
    bool add(int32_t steps, double speed);
    void finish() { finished_ = true; }  // no more moves will be added
    bool finished() const { return finished_; }
    uint32_t waiting() const { return source_.waiting(); }  // moves that can still change
    uint32_t free_moves() const { return finished_ ? 0 : kMaxMoves - waiting(); }

    // Only call this when the segment before has been fully sent. Needs a waiting move.
    void start_segment();
    bool segment_active() const { return active_; }  // false once it is fully packed

    // One span of look-ahead at a time, so a refill can do other work in between.
    // Call feed_one() until needs_feed() is false, then next().
    bool needs_feed() const;
    void feed_one();

    // Two cores instead: the feeding core calls feed_ahead() until it returns false, and
    // the packing core only calls mark() and next() while can_pack() is true.
    bool feed_ahead();
    bool can_pack();
    bool next(Packet& out, bool& forward);  // false when the segment has been fully packed

    // Take a mark just before each next(). stop() takes back every packet since the mark,
    // drops all later moves, and brakes from there. If there are no packets to take back,
    // use a new mark. Only call stop() once after begin().
    struct Mark {
        A2Packer::Mark packer;
        int64_t position;
        uint64_t steps, cycles;
        int last_dir;  // 0 = nothing packed yet in this segment
        bool valid;    // false if no steps were left
    };
    Mark mark(bool may_feed = true);  // false on the packing core, with two cores
    void stop(const Mark& mark);
    // Drops everything. Call begin() before adding more moves.
    void cancel();

    double speed() const { return speed_; }        // about the speed of the newest packet
    int64_t position() const { return position_; }  // at the newest packet, from begin()
    uint64_t planned_steps() const { return steps_; }    // since begin()
    uint64_t segment_cycles() const { return cycles_; }  // planned in this segment
    uint32_t late_steps() const { return late_ + packer_.late(); }

private:
    // Times are shared between cores in units of 1,024 cycles (7 us), so they fit in 32
    // bits and can be read in one go. They last 8 hours, for one segment.
    static constexpr int kSharedBits = 10;
    // Look-ahead goes this much further than packing needs, because it runs once a
    // millisecond. It also stops here if there are lots of tiny moves.
    static constexpr double kFeedSeconds = kSpareSeconds + 0.004;
    static constexpr uint32_t kFeedSpans = 400;
    static_assert(kFeedSpans > A2Packer::kSpansNeeded && kFeedSpans < SpanQueue::kSize);

    void pause_feeding();
    void publish_packed();

    uint32_t clock_, overhead_;
    MotionConfig config_{};
    MotionSource source_;
    SpanQueue queue_;
    Span spans_[SpanQueue::kSize];
    A2Packer packer_;
    StopRamp ramp_;
    bool finished_ = true, active_ = false, stopping_ = false;
    int last_dir_ = 0;
    int64_t position_ = 0;
    uint64_t steps_ = 0, cycles_ = 0;
    uint32_t late_ = 0;  // from earlier segments
    double speed_ = 0;

    // Two cores
    bool two_cores_ = false;
    std::atomic<bool> feeding_{false};      // feed_ahead() may use look-ahead
    std::atomic<bool> feeder_busy_{false};  // it's using it now
    std::atomic<bool> starving_{false};     // packing has run out of spans
    std::atomic<uint32_t> packed_until_{0}, planned_until_{0};
};
