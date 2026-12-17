#include "a2_packer.hpp"

#include <algorithm>
#include <cmath>

#include "a2_packer_impl.hpp"

void StopRamp::begin(const Span& from, uint32_t index, double accel) {
    const double t = from.time(index), v = from.speed(index);
    // Steps happen halfway between whole microsteps, so the end is half a step past
    // the last one. The small allowance keeps a move that is already braking on course.
    double brake = v * v / (2 * accel);
    const double distance = std::max(0.0, std::ceil(brake - 0.5 - 1e-3)) + 0.5;
    brake = std::min(brake, distance);
    const double wait = distance - brake;  // at constant speed, less than one step
    const double slow = brake > 0 ? v * v / (2 * brake) : accel;
    const double start = t + (v > 0 ? wait / v : 0), end = start + v / slow;
    const uint32_t steps = static_cast<uint32_t>(distance + 0.5);

    Span& first = spans_[0];
    first = {};
    first.count = 1;
    first.dir = from.dir;
    first.fast = true;
    first.step_time = v > 0 ? static_cast<float>(1 / v) : 1;
    first.from = t;
    first.from_cycles = static_cast<int64_t>(t);
    first.sign = 1;
    first.spacing = first.step_time;

    Span& ramp = spans_[1];
    ramp = {};
    ramp.count = steps - 1;
    ramp.dir = from.dir;
    ramp.fast = end - start <= 1.5e7 && distance <= 1024;  // the same limits as look-ahead
    if (ramp.fast) {  // worked out backwards from the stop
        ramp.from = end;
        ramp.from_cycles = static_cast<int64_t>(end);
        ramp.sign = -1;
        ramp.a2 = static_cast<float>(2 * slow);
        ramp.first = static_cast<float>(distance - 1);
        ramp.spacing = -1;
    } else {
        ramp.t0 = start;
        ramp.v0 = v;
        ramp.accel = -slow;
        ramp.s0 = 1 - wait;
        ramp.ds = 1;
    }
    count_ = steps > 1 ? 2 : 1;
    next_ = 0;
}

bool StopRamp::next(Span& out) {
    if (next_ >= count_) return false;
    out = spans_[next_++];
    return true;
}

uint32_t StopRamp::steps() const {
    return count_ == 0 ? 0 : count_ == 1 ? 1 : 1 + spans_[1].count;
}

void A2Packer::rewind(const Mark& mark) { restore(mark.when, mark.last_ideal, mark.late); }

void A2Packer::restore(int64_t when, int64_t last_ideal, uint32_t late) {
    span_.count = index_ = 0;
    have_next_time_ = false;
    guess_ = 1;
    late_ = late;
    when_ = when;
    last_ideal_ = last_ideal;
}

void A2Packer::begin(const MotionConfig& c, uint32_t packet_overhead) {
    span_ = {};
    index_ = late_ = 0;
    guess_ = 1;
    overhead_ = packet_overhead;
    max_count_ = c.max_count;
    half_gap_limit_ = c.half_gap_limit;
    limit_ = static_cast<int32_t>(c.tolerance);
    min_period_ = static_cast<int32_t>(c.min_gap);
    longest_ = static_cast<int32_t>(std::min<double>(c.max_packet_time, 1 << 28));
    when_ = last_ideal_ = 0;
    have_next_time_ = false;
}

int64_t A2Packer::next_time() {
    if (!have_next_time_) {
        next_time_ = span_.fast ? span_.from_cycles + static_cast<int32_t>(span_.offset(index_))
                                : static_cast<int64_t>(span_.time(index_));
        have_next_time_ = true;
    }
    return next_time_;
}

int32_t A2Packer::error_limit(int32_t gap) const {
    return half_gap_limit_ ? std::min(limit_, gap / 2) : limit_;
}

// Behind schedule. Each packet adds overhead, so one-step packets may never catch
// up. Use a bigger one while it would still end late.
void A2Packer::catch_up(LinearPacket& out) {
    const uint32_t most = std::min(max_count_, span_.count - index_);
    uint32_t n = 1;
    while (n * 2 <= most && static_cast<double>(when_ + overhead_ + int64_t(min_period_) * (n * 2)) >
                                span_.time(index_ + n * 2 - 1)) {
        n *= 2;
    }
    late_ += n;
    last_ideal_ = static_cast<int64_t>(span_.time(index_ + n - 1));
    out = {n, static_cast<uint32_t>(min_period_), span_.dir};
    when_ += overhead_ + int64_t(min_period_) * n;
    advance(n);
    guess_ = n;
}

template bool A2Packer::next(MotionSource&, LinearPacket&);
template bool A2Packer::next(SpanQueue&, LinearPacket&);
template bool A2Packer::next(StopRamp&, LinearPacket&);
