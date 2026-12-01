#include "path.hpp"

#include <algorithm>
#include <cmath>

double Span::exact_time(uint32_t i) const {
    const double s = s0 + i * ds;
    if (s <= 0) return t0;
    if (accel == 0) return t0 + s / v0;
    // This form of the solution also works when accel is 0.
    return t0 + 2 * s / (v0 + std::sqrt(std::max(0.0, v0 * v0 + 2 * accel * s)));
}

double Span::speed(uint32_t i) const {
    if (step_time > 0) return 1 / static_cast<double>(step_time);
    if (fast) {
        const float s = first + static_cast<float>(i) * spacing;
        return std::sqrt(std::max(0.0f, v2 + a2 * s)) / std::fabs(spacing);
    }
    return std::sqrt(std::max(0.0, v0 * v0 + 2 * accel * (s0 + i * ds))) / ds;
}

void MotionSource::begin(const Move* moves, uint32_t count, uint32_t total,
                         const MotionConfig& c) {
    moves_ = moves;
    count_ = count;
    total_ = total;
    live_ = false;
    reset(c);
}

void MotionSource::begin_live(const MotionConfig& c) {
    moves_ = nullptr;
    count_ = total_ = 0;
    live_ = true;
    reset(c);
}

void MotionSource::clear() {
    first_ = size_ = ready_ = known_ = 0;
    have_previous_ = false;
    entry2_ = 0;
    phase_ = 3;
    last_phase_ = 2;
    steps_ = used_ = 0;
    x_ = position_ = 0;
}

void MotionSource::reset(const MotionConfig& c) {
    clock_ = c.clock_hz;
    accel_ = c.accel / (clock_ * clock_);
    accel_f_ = static_cast<float>(accel_);
    accel2_f_ = static_cast<float>(2 * accel_);
    half_inverse_ = static_cast<float>(0.5 / accel_);
    // Klipper's junction deviation: corner_speed^2 * (sqrt(2) - 1) / accel
    const double corner = c.corner_speed / clock_;
    corner_ = static_cast<float>(corner * corner * (std::sqrt(2.0) - 1));  // deviation * accel
    loaded_ = done_ = 0;
    time_ = 0;
    clear();
}

void MotionSource::append(const Move& m) {
    const float length = std::sqrt(m.dx * m.dx + m.dy * m.dy);
    if (length < 1e-6f || m.speed <= 0) return;
    Block& b = block(size_++);
    const float speed = m.speed / static_cast<float>(clock_), scale = 1 / length;
    b = {length, m.dx * scale, m.dy * scale, m.dx, speed * speed, 0, 0};
    if (have_previous_) {
        const float dot = b.ux * prev_ux_ + b.uy * prev_uy_;
        float limit = std::min(prev_speed2_, b.speed2);
        if (dot < 0.999999f) {
            const float half = std::sqrt(std::max(0.0f, 0.5f * (1 + dot)));
            limit = std::min(limit, half < 1e-4f ? 0.0f : corner_ * half / (1 - half));
        }
        b.max_entry2 = limit;
    }
    have_previous_ = true;
    prev_ux_ = b.ux;
    prev_uy_ = b.uy;
    prev_speed2_ = b.speed2;
}

// Works backwards from a stop at the end of the window.
void MotionSource::plan_window() {
    float exit2 = 0;
    for (uint32_t i = size_; i-- > 0;) {
        Block& b = block(i);
        exit2 = std::min(b.max_entry2, exit2 + accel2_f_ * b.length);
        // If this speed is the same as last time, so is every one before it.
        if (i < known_ && exit2 == b.entry2) break;
        b.entry2 = exit2;
    }
    known_ = size_;
}

void MotionSource::refill() {
    if (live_) {  // fix one move at a time. Adding moves later can only raise its end speed
        if (known_ != size_) plan_window();
        ready_ = std::min<uint32_t>(size_, 1);
        return;
    }
    while (size_ < kWindow && loaded_ < total_) append(moves_[loaded_++ % count_]);
    plan_window();
    ready_ = loaded_ < total_ ? std::min(size_, kGroup) : size_;
}

bool MotionSource::add(const Move& move) {
    if (size_ == kWindow) return false;
    append(move);
    return true;
}

bool MotionSource::plan_short(const Block& b, float end2) {
    const float length = b.length, speed2 = b.speed2, entry2 = entry2_;
    if (entry2 == speed2 && end2 == speed2) {  // full speed all the way
        const float v = std::sqrt(speed2);
        short_phases_[1] = {v, v, length, length / v};
        phase_ = last_phase_ = 1;
        return short_phases_[1].duration <= kShortTime;
    }
    const float peak2 = std::max({std::min(speed2, accel_f_ * length + 0.5f * (entry2 + end2)),
                                  entry2, end2});
    const float up = (peak2 - entry2) * half_inverse_, down = (peak2 - end2) * half_inverse_;
    float flat = length - up - down;
    if (flat < length * 1e-6f) flat = 0;  // only rounding
    const float v0 = std::sqrt(entry2), peak = std::sqrt(peak2), v1 = std::sqrt(end2);
    const float inverse = 2 * half_inverse_;
    short_phases_[0] = {v0, peak, up, (peak - v0) * inverse};
    short_phases_[1] = {peak, peak, flat, flat / peak};
    short_phases_[2] = {peak, v1, down, (peak - v1) * inverse};
    phase_ = 0;
    last_phase_ = down > 0 ? 2 : flat > 0 ? 1 : 0;
    return short_phases_[0].duration <= kShortTime && short_phases_[1].duration <= kShortTime &&
           short_phases_[2].duration <= kShortTime;
}

void MotionSource::plan_long(const Block& b, double entry2, double end2) {
    const double length = b.length, speed2 = b.speed2;
    if (entry2 == speed2 && end2 == speed2) {
        const double v = std::sqrt(speed2);
        phases_[1] = {v, v, 0, length, length / v};
        phase_ = last_phase_ = 1;
        return;
    }
    const double peak2 = std::max({std::min(speed2, accel_ * length + 0.5 * (entry2 + end2)),
                                   entry2, end2});
    const double half = 0.5 / accel_, inverse = 1 / accel_;
    const double up = (peak2 - entry2) * half, down = (peak2 - end2) * half;
    double flat = length - up - down;
    if (flat < length * 1e-6) flat = 0;  // only rounding
    const double v0 = std::sqrt(entry2), peak = std::sqrt(peak2), v1 = std::sqrt(end2);
    phases_[0] = {v0, peak, accel_, up, (peak - v0) * inverse};
    phases_[1] = {peak, peak, 0, flat, flat / peak};
    phases_[2] = {peak, v1, -accel_, down, (peak - v1) * inverse};
    phase_ = 0;
    last_phase_ = down > 0 ? 2 : flat > 0 ? 1 : 0;
}

bool MotionSource::start_block() {
    if (ready_ == 0) refill();
    if (size_ == 0) return false;
    const Block b = block(0);
    const float end2 = size_ > 1 ? std::min(block(1).entry2, entry2_ + accel2_f_ * b.length) : 0.0f;
    first_ = (first_ + 1) % kWindow;
    --size_;
    --ready_;
    if (known_) --known_;
    ++done_;

    // Floats are accurate enough for short moves. Up to 2,000 microsteps, they put some
    // steps 1 us off. Longer moves need planning less often, so doubles cost little.
    length_ = b.length;
    short_ = b.length <= kShortLength && plan_short(b, end2);
    if (!short_) plan_long(b, entry2_, end2);
    entry2_ = end2;

    // A step happens halfway between two microstep positions. Split dx into whole
    // and fractional parts, so converting it to fixed point is quick and exact enough.
    constexpr int64_t kOne = int64_t(1) << kPositionBits;
    const int32_t whole = static_cast<int32_t>(b.dx);
    const int64_t end_x = x_ + whole * kOne +
                          static_cast<int32_t>((b.dx - static_cast<float>(whole)) * float(kOne));
    const int64_t to = (end_x + kOne / 2) >> kPositionBits;
    const int32_t steps = static_cast<int32_t>(to - position_);
    steps_ = static_cast<uint32_t>(steps < 0 ? -steps : steps);
    used_ = 0;
    if (steps_) {
        dir_ = steps > 0 ? 1 : -1;
        // Work out ds from the length, not 1 / ux. ux can be rounded to just under 1
        // even when only X moves, which adds up to 10 us over a long move.
        const int64_t gap = position_ * kOne + dir_ * (kOne / 2) - x_;  // to the first step
        const int64_t ahead = std::max<int64_t>(0, dir_ * gap);
        if (short_) {
            per_step_ = std::fabs(b.ux);
            ds_f_ = b.length / std::fabs(b.dx);
            s_first_f_ = static_cast<float>(static_cast<uint32_t>(ahead)) * (1 / float(kOne)) * ds_f_;
            phase_start_f_ = 0;
        } else {
            ds_ = static_cast<double>(b.length) / std::fabs(static_cast<double>(b.dx));
            s_first_ = static_cast<double>(ahead) / double(kOne) * ds_;
            phase_start_ = 0;
        }
    }
    x_ = end_x;
    position_ = to;
    return true;
}

bool MotionSource::next(Span& out) {
    for (;;) {
        if (phase_ > last_phase_ && !start_block()) return false;
        if (short_ ? next_short(out) : next_long(out)) return true;
    }
}

bool MotionSource::next_short(Span& out) {
    while (phase_ <= last_phase_) {
        const ShortPhase& p = short_phases_[phase_];
        const int64_t start = time_;
        time_ += static_cast<int32_t>(p.duration * float(kTimeUnit) + 0.5f);
        uint32_t n = steps_ - used_;
        if (n && p.length <= 0 && phase_ < last_phase_) n = 0;
        float first = 0;
        if (n) {
            first = s_first_f_ + static_cast<float>(used_) * ds_f_ - phase_start_f_;
            if (phase_ < last_phase_) {  // the last phase takes whatever is left
                const float room = p.length - first;
                if (room < 0) {
                    n = 0;
                } else {
                    const float fit = room * per_step_;
                    if (fit + 1 < static_cast<float>(n)) n = static_cast<uint32_t>(fit) + 1;
                }
            }
        }
        if (n) {
            const bool slowing = phase_ == 2;
            const int64_t from = slowing ? time_ : start;
            out.count = n;
            out.dir = dir_;
            out.fast = true;
            out.from = static_cast<double>(from) * (1 / kTimeUnit);
            out.from_cycles = from >> kTimeBits;
            out.sign = slowing ? -1.0f : 1.0f;
            out.v = slowing ? p.v1 : p.v0;
            out.v2 = out.v * out.v;
            out.a2 = accel2_f_;
            if (phase_ == 1) {  // cycles instead of distance
                const float inverse = 1 / p.v0;
                out.step_time = ds_f_ * inverse;
                out.first = first * inverse;
                out.spacing = out.step_time;
            } else {
                out.step_time = 0;
                // Rounding can make the phases slightly longer or shorter than the move.
                // Near a stop that matters most, so measure from the end of the move.
                out.first = slowing ? length_ - (s_first_f_ + static_cast<float>(used_) * ds_f_) : first;
                out.spacing = slowing ? -ds_f_ : ds_f_;
            }
        }
        used_ += n;
        phase_start_f_ += p.length;
        ++phase_;
        if (n) return true;
    }
    return false;
}

bool MotionSource::next_long(Span& out) {
    while (phase_ <= last_phase_) {
        const Phase& p = phases_[phase_];
        const double start = end_time();
        time_ += static_cast<int64_t>(p.duration * kTimeUnit + 0.5);
        uint32_t n = steps_ - used_;
        if (n && p.length <= 0 && phase_ < last_phase_) n = 0;
        double first = 0;
        if (n) {
            first = s_first_ + used_ * ds_ - phase_start_;
            if (phase_ < last_phase_) {
                const double room = p.length - first;
                if (room < 0) {
                    n = 0;
                } else {
                    const double fit = std::floor(room / ds_) + 1;
                    if (fit < n) n = static_cast<uint32_t>(fit);
                }
            }
        }
        if (n) {
            // As in next_short(), measure slowing down from the end of the move.
            if (p.accel < 0) first = p.length - (length_ - (s_first_ + used_ * ds_));
            out.count = n;
            out.dir = dir_;
            out.step_time = p.accel == 0 ? static_cast<float>(ds_) / static_cast<float>(p.v0) : 0;
            // Within these limits (100 ms and 1,024 microsteps), motion_test checks
            // that steps are less than 0.2 us off.
            out.fast = p.duration <= 1.5e7 && p.length <= 1024;
            if (out.fast) {
                const bool slowing = p.accel < 0;
                out.from = slowing ? start + p.duration : start;
                out.from_cycles = static_cast<int64_t>(out.from);
                out.sign = slowing ? -1.0f : 1.0f;
                out.v = static_cast<float>(slowing ? p.v1 : p.v0);
                out.v2 = out.v * out.v;
                out.a2 = accel2_f_;
                out.first = static_cast<float>(slowing ? p.length - first : first);
                out.spacing = static_cast<float>(slowing ? -ds_ : ds_);
                if (p.accel == 0) {  // cycles instead of distance
                    out.first /= out.v;
                    out.spacing = out.step_time;
                }
            } else {
                out.t0 = start;
                out.v0 = p.v0;
                out.accel = p.accel;
                out.s0 = first;
                out.ds = ds_;
            }
        }
        used_ += n;
        phase_start_ += p.length;
        ++phase_;
        if (n) return true;
    }
    return false;
}

bool SpanQueue::feed(MotionSource& source) {
    while (head_.load(std::memory_order_relaxed) - tail_.load(std::memory_order_acquire) < kSize) {
        if (!feed_one(source)) return false;
    }
    return !done_.load(std::memory_order_relaxed);
}

bool SpanQueue::feed_one(MotionSource& source) {
    if (done_.load(std::memory_order_relaxed)) return false;
    const uint32_t head = head_.load(std::memory_order_relaxed);
    if (!source.next(slots_[head % kSize])) {
        done_.store(true, std::memory_order_release);
        return false;
    }
    head_.store(head + 1, std::memory_order_release);
    return true;
}
