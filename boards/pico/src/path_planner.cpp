#include "path_planner.hpp"

void PathPlanner::begin(double accel, double limit_us, uint32_t min_period_cycles,
                        bool two_cores) {
    pause_feeding();
    two_cores_ = two_cores;
    config_ = {};
    config_.clock_hz = clock_;
    config_.accel = accel;
    config_.corner_speed = 0;  // one axis: joins are straight on or a full reversal
    config_.tolerance = limit_us * 1e-6 * clock_;
    config_.min_gap = min_period_cycles;
    config_.max_count = 65535;
    config_.max_packet_time = MergedPacker::kMaxPacketSeconds * clock_;
    source_.begin_live(config_);
    queue_.begin(spans_);
    packer_.begin(config_, overhead_);
    ramp_.clear();
    finished_ = active_ = stopping_ = false;
    last_dir_ = 0;
    position_ = 0;
    steps_ = cycles_ = 0;
    late_ = 0;
    speed_ = 0;
}

bool PathPlanner::add(int32_t steps, double speed) {
    if (finished_ || steps == 0 || steps > kMaxSteps || steps < -kMaxSteps || !(speed > 0)) {
        return false;
    }
    return source_.add({static_cast<float>(steps), 0, static_cast<float>(speed)});
}

void PathPlanner::start_segment() {
    pause_feeding();
    late_ += packer_.late();
    source_.restart_clock();
    queue_.begin(spans_);
    packer_.begin(config_, overhead_);
    ramp_.clear();
    stopping_ = false;
    active_ = true;
    last_dir_ = 0;
    cycles_ = 0;
    starving_.store(false, std::memory_order_relaxed);
    packed_until_.store(0, std::memory_order_relaxed);
    planned_until_.store(0, std::memory_order_relaxed);
    feeding_.store(two_cores_);
}

// Afterwards, feed_ahead() leaves look-ahead alone until feeding_ is set again. Either
// it sees feeding_ is false, or this sees that it's busy and waits (for one span). Both
// need the default, strictest memory order for that.
void PathPlanner::pause_feeding() {
    feeding_.store(false);
    while (feeder_busy_.load()) {}
}

bool PathPlanner::feed_ahead() {
    feeder_busy_.store(true);
    bool fed = false;
    if (feeding_.load() && !queue_.done() && queue_.size() < kFeedSpans) {
        const double wanted = static_cast<double>(packed_until_.load()) * (1 << kSharedBits) +
                              kFeedSeconds * clock_;
        if (starving_.load() || source_.end_time() < wanted) {
            starving_.store(false);
            fed = queue_.feed_one(source_);
            // Rounded down, and after the span is in the queue, so it's never too late.
            planned_until_.store(static_cast<uint32_t>(
                static_cast<uint64_t>(source_.end_time()) >> kSharedBits));
        }
    }
    feeder_busy_.store(false);
    return fed;
}

bool PathPlanner::can_pack() {
    if (!active_) return false;
    // Check done() first. Once it's true, every span is already in the queue.
    if (stopping_ || queue_.done() || queue_.size() >= A2Packer::kSpansNeeded) return true;
    if (packer_.empty() && queue_.size() == 0) {
        starving_.store(true);
        return false;
    }
    return static_cast<double>(planned_until_.load()) * (1 << kSharedBits) >=
           static_cast<double>(packer_.when()) + kSpareSeconds * clock_;
}

void PathPlanner::publish_packed() {
    packed_until_.store(static_cast<uint32_t>(static_cast<uint64_t>(packer_.when()) >> kSharedBits));
}

bool PathPlanner::needs_feed() const {
    if (!active_ || stopping_ || queue_.done() || queue_.size() >= A2Packer::kSpansNeeded) return false;
    if (packer_.empty() && queue_.size() == 0) return true;
    return source_.end_time() < static_cast<double>(packer_.when()) + kSpareSeconds * clock_;
}

void PathPlanner::feed_one() { queue_.feed_one(source_); }

bool PathPlanner::next(Packet& out, bool& forward) {
    LinearPacket packet;
    if (!active_ || !(stopping_ ? packer_.next(ramp_, packet) : packer_.next(queue_, packet))) {
        active_ = false;
        speed_ = 0;
        return false;
    }
    out = {packet.count, packet.period};
    forward = packet.dir > 0;
    last_dir_ = packet.dir;
    position_ += packet.dir * static_cast<int64_t>(packet.count);
    steps_ += packet.count;
    cycles_ += static_cast<uint64_t>(packet.count) * packet.period + overhead_;
    speed_ = static_cast<double>(clock_) / packet.period;
    publish_packed();
    return true;
}

PathPlanner::Mark PathPlanner::mark(bool may_feed) {
    while (may_feed && needs_feed()) feed_one();  // or motion still in look-ahead would be missed
    Mark m{};
    m.valid = active_ && (stopping_ ? packer_.mark(ramp_, m.packer) : packer_.mark(queue_, m.packer));
    m.position = position_;
    m.steps = steps_;
    m.cycles = cycles_;
    m.last_dir = last_dir_;
    return m;
}

void PathPlanner::stop(const Mark& m) {
    pause_feeding();
    finished_ = true;
    source_.clear();
    if (!m.valid) return;  // every step has been sent, ending in a stop
    // Rewind even if the whole segment has been packed. The packets that were taken
    // back include the ones that slow down.
    active_ = true;
    queue_.begin(spans_);
    packer_.rewind(m.packer);
    position_ = m.position;
    steps_ = m.steps;
    cycles_ = m.cycles;
    last_dir_ = m.last_dir;
    stopping_ = true;
    ramp_.clear();
    // At a reversal, or before the first step, the motor is already at rest.
    if (m.last_dir == m.packer.span.dir) {
        ramp_.begin(m.packer.span, m.packer.index,
                    config_.accel / (config_.clock_hz * config_.clock_hz));
    }
}

void PathPlanner::cancel() {
    pause_feeding();
    finished_ = true;
    active_ = false;
    source_.clear();
    queue_.begin(spans_);
    speed_ = 0;
}
