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

void PathConstants::set(const MotionConfig& c) {
    clock = c.clock_hz;
    accel = c.accel / (clock * clock);
    accel_f = static_cast<float>(accel);
    accel2_f = static_cast<float>(2 * accel);
    half_inverse = static_cast<float>(0.5 / accel);
}

namespace {
// Limits for float math: 100 ms, so a phase's time still fits in 32 bits. Up to 2,000
// microsteps, floats put some steps 1 us off. Longer moves need planning less often,
// so doubles cost little.
constexpr float kShortLength = 256, kShortTime = 1.5e7f;

int32_t short_time(float duration) {
    return static_cast<int32_t>(duration * float(kTimeUnit) + 0.5f);
}
int64_t long_time(double duration) { return static_cast<int64_t>(duration * kTimeUnit + 0.5); }

template <class Phase>
void plan_long_phases(const PlannedMove& m, double accel, Phase (&phases)[3], int& first, int& last) {
    const double length = m.length, speed2 = m.speed2, entry2 = m.entry2, end2 = m.end2;
    if (entry2 == speed2 && end2 == speed2) {
        const double v = std::sqrt(speed2);
        phases[1] = {v, v, 0, length, length / v};
        first = last = 1;
        return;
    }
    const double peak2 = std::max({std::min(speed2, accel * length + 0.5 * (entry2 + end2)),
                                   entry2, end2});
    const double half = 0.5 / accel, inverse = 1 / accel;
    const double up = (peak2 - entry2) * half, down = (peak2 - end2) * half;
    double flat = length - up - down;
    if (flat < length * 1e-6) flat = 0;  // only rounding
    const double v0 = std::sqrt(entry2), peak = std::sqrt(peak2), v1 = std::sqrt(end2);
    phases[0] = {v0, peak, accel, up, (peak - v0) * inverse};
    phases[1] = {peak, peak, 0, flat, flat / peak};
    phases[2] = {peak, v1, -accel, down, (peak - v1) * inverse};
    first = 0;
    last = down > 0 ? 2 : flat > 0 ? 1 : 0;
}
}  // namespace

void PlannedMove::plan(const PathConstants& k) {
    is_short = false;
    if (length > kShortLength) return;
    if (entry2 == speed2 && end2 == speed2) {  // full speed all the way
        const float v = std::sqrt(speed2);
        phases[1] = {v, v, length, length / v};
        first_phase = last_phase = 1;
        is_short = phases[1].duration <= kShortTime;
        return;
    }
    const float peak2 = std::max({std::min(speed2, k.accel_f * length + 0.5f * (entry2 + end2)),
                                  entry2, end2});
    const float up = (peak2 - entry2) * k.half_inverse, down = (peak2 - end2) * k.half_inverse;
    float flat = length - up - down;
    if (flat < length * 1e-6f) flat = 0;  // only rounding
    const float v0 = std::sqrt(entry2), peak = std::sqrt(peak2), v1 = std::sqrt(end2);
    const float inverse = 2 * k.half_inverse;
    phases[0] = {v0, peak, up, (peak - v0) * inverse};
    phases[1] = {peak, peak, flat, flat / peak};
    phases[2] = {peak, v1, down, (peak - v1) * inverse};
    first_phase = 0;
    last_phase = down > 0 ? 2 : flat > 0 ? 1 : 0;
    is_short = phases[0].duration <= kShortTime && phases[1].duration <= kShortTime &&
               phases[2].duration <= kShortTime;
}

int64_t move_duration(const PlannedMove& m, const PathConstants& k) {
    int64_t total = 0;
    if (m.is_short) {
        for (int i = m.first_phase; i <= m.last_phase; ++i) total += short_time(m.phases[i].duration);
    } else {
        struct { double v0, v1, accel, length, duration; } phases[3];
        int first, last;
        plan_long_phases(m, k.accel, phases, first, last);
        for (int i = first; i <= last; ++i) total += long_time(phases[i].duration);
    }
    return total;
}

PathState path_state(const PlannedMove& m, const PathConstants& k, int64_t time) {
    struct Phase { double v0, v1, accel, length, duration; } phases[3];
    int first = m.first_phase, last = m.last_phase;
    if (m.is_short) {
        for (int i = first; i <= last; ++i) {
            const ShortPhase& p = m.phases[i];
            phases[i] = {p.v0, p.v1, i == 0 ? k.accel : i == 2 ? -k.accel : 0, p.length, p.duration};
        }
    } else {
        plan_long_phases(m, k.accel, phases, first, last);
    }
    double distance = 0, t = static_cast<double>(time) / kTimeUnit;
    for (int i = first; i <= last; ++i) {
        const Phase& p = phases[i];
        if (t <= p.duration) {
            const double v = std::max(0.0, p.v0 + p.accel * t);
            return {distance + (p.v0 + v) / 2 * t, v * v, i};
        }
        t -= p.duration;
        distance += p.length;
    }
    return {m.length, m.end2, last};
}

void AxisSteps::reset(const PathConstants& constants) {
    constants_ = constants;
    time_ = 0;
    clear();
}

void AxisSteps::clear() {
    move_ = nullptr;
    phase_ = 3;
    last_phase_ = 2;
    steps_ = used_ = 0;
    x_ = position_ = 0;
}

void AxisSteps::start(const PlannedMove& move, float d, int64_t start, uint32_t skip) {
    move_ = &move;
    time_ = start;
    if (move.is_short) {
        phase_ = move.first_phase;
        last_phase_ = move.last_phase;
    } else {
        plan_long_phases(move, constants_.accel, phases_, phase_, last_phase_);
    }

    constexpr int64_t kOne = int64_t(1) << kPositionBits;
    const int64_t end_x = add_distance(x_, d);
    const int64_t to = nearest_step(end_x);
    const int32_t steps = static_cast<int32_t>(to - position_);
    steps_ = static_cast<uint32_t>(steps < 0 ? -steps : steps);
    used_ = std::min(skip, steps_);
    if (steps_) {
        dir_ = steps > 0 ? 1 : -1;
        // Work out ds from the length, not 1 / its share of the direction. That can be
        // rounded to just under 1 even when only this axis moves, which adds up to
        // 10 us over a long move.
        const int64_t gap = position_ * kOne + dir_ * (kOne / 2) - x_;  // to the first step
        const int64_t ahead = std::max<int64_t>(0, dir_ * gap);
        if (move.is_short) {
            const float scale = 1 / move.length;
            per_step_ = std::fabs(d * scale);
            ds_f_ = move.length / std::fabs(d);
            s_first_f_ = static_cast<float>(static_cast<uint32_t>(ahead)) * (1 / float(kOne)) * ds_f_;
            phase_start_f_ = 0;
        } else {
            ds_ = static_cast<double>(move.length) / std::fabs(static_cast<double>(d));
            s_first_ = static_cast<double>(ahead) / double(kOne) * ds_;
            phase_start_ = 0;
        }
    }
    x_ = end_x;
    position_ = to;
}

bool AxisSteps::next(Span& out) {
    if (!move_) return false;
    return move_->is_short ? next_short(out) : next_long(out);
}

bool AxisSteps::next_short(Span& out) {
    while (phase_ <= last_phase_) {
        const ShortPhase& p = move_->phases[phase_];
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
            out.a2 = constants_.accel2_f;
            if (phase_ == 1) {  // cycles instead of distance
                const float inverse = 1 / p.v0;
                out.step_time = ds_f_ * inverse;
                out.first = first * inverse;
                out.spacing = out.step_time;
            } else {
                out.step_time = 0;
                // Rounding can make the phases slightly longer or shorter than the move.
                // Near a stop that matters most, so measure from the end of the move.
                out.first = slowing ? move_->length - (s_first_f_ + static_cast<float>(used_) * ds_f_) : first;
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

bool AxisSteps::next_long(Span& out) {
    while (phase_ <= last_phase_) {
        const Phase& p = phases_[phase_];
        const double start = static_cast<double>(time_) / kTimeUnit;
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
            if (p.accel < 0) first = p.length - (move_->length - (s_first_ + used_ * ds_));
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
                out.a2 = constants_.accel2_f;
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

template <int N>
void LookAhead<N>::begin(const MoveN* moves, uint32_t count, uint32_t total, const MotionConfig& c) {
    moves_ = moves;
    count_ = count;
    total_ = total;
    live_ = false;
    reset(c);
}

template <int N>
void LookAhead<N>::begin_live(const MotionConfig& c) {
    moves_ = nullptr;
    count_ = total_ = 0;
    live_ = true;
    reset(c);
}

template <int N>
void LookAhead<N>::clear() {
    first_ = size_ = ready_ = known_ = 0;
    have_previous_ = false;
    entry2_ = 0;
}

template <int N>
void LookAhead<N>::reset(const MotionConfig& c) {
    constants_.set(c);
    // Klipper's junction deviation: corner_speed^2 * (sqrt(2) - 1) / accel
    const double corner = c.corner_speed / constants_.clock;
    corner_ = static_cast<float>(corner * corner * (std::sqrt(2.0) - 1));  // deviation * accel
    static_assert(N <= 4, "MotionConfig::weight has 4 axes");
    for (int i = 0; i < N; ++i) weight_[i] = c.weight[i];
    loaded_ = done_ = 0;
    clear();
}

template <int N>
void LookAhead<N>::append(const MoveN& m) {
    float square = 0;
    for (int i = 0; i < N; ++i) {
        const float part = weight_[i] * axis_part(m, i);
        square += part * part;
    }
    const float length = std::sqrt(square);
    if (length < 1e-6f || m.speed <= 0) return;
    Block& b = block(size_++);
    const float speed = m.speed / static_cast<float>(constants_.clock), scale = 1 / length;
    b.length = length;
    for (int i = 0; i < N; ++i) {
        b.d[i] = axis_part(m, i);
        b.u[i] = weight_[i] * b.d[i] * scale;  // the real direction, for corners
    }
    b.speed2 = speed * speed;
    b.max_entry2 = b.entry2 = 0;
    if (have_previous_) {
        float dot = b.u[0] * prev_u_[0];
        for (int i = 1; i < N; ++i) dot += b.u[i] * prev_u_[i];
        float limit = std::min(prev_speed2_, b.speed2);
        if (dot < 0.999999f) {
            const float half = std::sqrt(std::max(0.0f, 0.5f * (1 + dot)));
            limit = std::min(limit, half < 1e-4f ? 0.0f : corner_ * half / (1 - half));
        }
        b.max_entry2 = limit;
    }
    have_previous_ = true;
    for (int i = 0; i < N; ++i) prev_u_[i] = b.u[i];
    prev_speed2_ = b.speed2;
}

// Works backwards from a stop at the end of the window.
template <int N>
void LookAhead<N>::plan_window() {
    float exit2 = 0;
    for (uint32_t i = size_; i-- > 0;) {
        Block& b = block(i);
        exit2 = std::min(b.max_entry2, exit2 + constants_.accel2_f * b.length);
        // If this speed is the same as last time, so is every one before it.
        if (i < known_ && exit2 == b.entry2) break;
        b.entry2 = exit2;
    }
    known_ = size_;
}

template <int N>
void LookAhead<N>::refill() {
    if (live_) {  // fix one move at a time. Adding moves later can only raise its end speed
        if (known_ != size_) plan_window();
        ready_ = std::min<uint32_t>(size_, 1);
        return;
    }
    while (size_ < kWindow && loaded_ < total_) append(moves_[loaded_++ % count_]);
    plan_window();
    ready_ = loaded_ < total_ ? std::min(size_, kGroup) : size_;
}

template <int N>
bool LookAhead<N>::add(const MoveN& move) {
    if (size_ == kWindow) return false;
    append(move);
    return true;
}

template <int N>
void LookAhead<N>::drop_first() {
    first_ = (first_ + 1) % kWindow;
    --size_;
    if (ready_) --ready_;
    if (known_) --known_;
    ++done_;
}

template <int N>
bool LookAhead<N>::next(PlannedMove& plan, float (&d)[N]) {
    if (ready_ == 0) refill();
    if (size_ == 0) return false;
    const Block& b = block(0);
    const float end2 = size_ > 1 ? std::min(block(1).entry2, entry2_ + constants_.accel2_f * b.length)
                                 : 0.0f;
    plan.length = b.length;
    plan.entry2 = entry2_;
    plan.speed2 = b.speed2;
    plan.end2 = end2;
    for (int i = 0; i < N; ++i) d[i] = b.d[i];
    plan.plan(constants_);
    entry2_ = end2;
    drop_first();
    return true;
}

template <int N>
bool LookAhead<N>::take(float& length, float (&d)[N]) {
    if (size_ == 0 && !live_) refill();
    if (size_ == 0) return false;
    const Block& b = block(0);
    length = b.length;
    for (int i = 0; i < N; ++i) d[i] = b.d[i];
    drop_first();
    return true;
}

template class LookAhead<2>;
template class LookAhead<4>;
#if defined(MOTION_AXES) && MOTION_AXES != 2 && MOTION_AXES != 4
template class LookAhead<MOTION_AXES>;  // a board built with another number of axes
#endif

void MotionSource::begin(const Move* moves, uint32_t count, uint32_t total, const MotionConfig& c) {
    look_.begin(moves, count, total, c);
    steps_.reset(look_.constants());
    moving_ = false;
}

void MotionSource::begin_live(const MotionConfig& c) {
    look_.begin_live(c);
    steps_.reset(look_.constants());
    moving_ = false;
}

void MotionSource::clear() {
    look_.clear();
    steps_.clear();
    moving_ = false;
}

bool MotionSource::next(Span& out) {
    for (;;) {
        if (!moving_) {
            float d[2];
            if (!look_.next(plan_, d)) return false;
            steps_.start(plan_, d[0], steps_.time());
            moving_ = true;
        }
        if (steps_.next(out)) return true;
        moving_ = false;
    }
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
