#include "planner.hpp"

#include <algorithm>
#include <cmath>

void Planner::begin(uint32_t steps, const MotionParams& params) {
    p_ = params;
    if (p_.accel <= 0) {
        p_.accel = 0;
        p_.start_speed = p_.speed;
    }
    p_.start_speed = std::min(p_.start_speed, p_.speed);
    remaining_ = steps;
    planned_ = 0;
    cycles_ = 0;
    v_ = p_.start_speed;
    carry_ = 0;
    if (p_.merged) {
        merged_.begin(steps, p_.start_speed, p_.speed, p_.accel, p_.limit_us, min_period_);
    }
}

bool Planner::next(Packet& out) {
    if (remaining_ == 0) return false;
    if (p_.merged) {
        merged_.next(out);
        v_ = merged_.speed();
    } else {
        next_batch(out);
    }
    cycles_ += static_cast<uint64_t>(out.count) * out.period_cycles + overhead_;
    planned_ += out.count;
    remaining_ -= out.count;
    return true;
}

void Planner::next_batch(Packet& out) {
    const double wanted = std::floor(v_ * p_.batch_us * 1e-6 + 0.5);
    uint32_t n = wanted < 1 ? 1
               : wanted >= remaining_ ? remaining_
               : static_cast<uint32_t>(wanted);
    if (p_.max_batch_steps) n = std::min(n, p_.max_batch_steps);
    const double v0_sq = p_.start_speed * p_.start_speed;
    const double dv_sq = 2 * p_.accel * n;

    // Fastest speed that still leaves room to brake, limited by acceleration.
    const double brake = std::sqrt(v0_sq + 2 * p_.accel * (remaining_ - n));
    const double lowest = std::sqrt(std::max(v0_sq, v_ * v_ - dv_sq));
    const double highest = std::sqrt(v_ * v_ + dv_sq);
    const double v_end = std::max(lowest, std::min({p_.speed, brake, highest}));

    // Constant acceleration covers n steps in n / (average speed).
    const double ideal = 2.0 * n / (v_ + v_end) * clock_hz_ + carry_;
    double period = std::floor((ideal - overhead_) / n);
    if (period < min_period_) {
        period = min_period_;
        carry_ = 0;  // never repay time by exceeding the pulse limits
    } else {
        carry_ = ideal - (period * n + overhead_);
    }

    out = {n, static_cast<uint32_t>(period)};
    v_ = v_end;
}

void Planner::rewind(const Mark& mark) {
    merged_.rewind(mark.packer);
    remaining_ = mark.remaining;
    planned_ = mark.planned;
    cycles_ = mark.cycles;
    v_ = merged_.speed();
}

void Planner::decelerate_to_stop() {
    if (p_.merged) {
        remaining_ = merged_.decelerate_to_stop();
        return;
    }
    if (p_.accel <= 0) {
        remaining_ = 0;
        return;
    }
    const double v0_sq = p_.start_speed * p_.start_speed;
    const double distance = std::ceil((v_ * v_ - v0_sq) / (2 * p_.accel));
    if (distance < remaining_) remaining_ = static_cast<uint32_t>(std::max(0.0, distance));
}
