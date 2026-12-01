#include "path_planner.hpp"

void PathPlanner::begin(double accel, double limit_us, uint32_t min_period_cycles) {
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
    late_ += packer_.late();
    source_.restart_clock();
    queue_.begin(spans_);
    packer_.begin(config_, overhead_);
    ramp_.clear();
    stopping_ = false;
    active_ = true;
    last_dir_ = 0;
    cycles_ = 0;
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
    return true;
}

PathPlanner::Mark PathPlanner::mark() {
    while (needs_feed()) feed_one();  // or motion still in look-ahead would be missed
    Mark m{};
    m.valid = active_ && (stopping_ ? packer_.mark(ramp_, m.packer) : packer_.mark(queue_, m.packer));
    m.position = position_;
    m.steps = steps_;
    m.cycles = cycles_;
    m.last_dir = last_dir_;
    return m;
}

void PathPlanner::stop(const Mark& m) {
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
    finished_ = true;
    active_ = false;
    source_.clear();
    queue_.begin(spans_);
    speed_ = 0;
}
