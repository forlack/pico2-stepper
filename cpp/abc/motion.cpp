#include "motion.hpp"

#include <algorithm>
#include <cmath>

double Span::exact_time(uint32_t i) const {
    const double s = s0 + i * ds;
    if (s <= 0) return t0;
    if (accel == 0) return t0 + s / v0;
    // This form of the solution also works when accel is 0.
    return t0 + 2 * s / (v0 + std::sqrt(std::max(0.0, v0 * v0 + 2 * accel * s)));
}

void MotionSource::begin(const Move* moves, uint32_t count, uint32_t total,
                         const MotionConfig& c) {
    moves_ = moves;
    count_ = count;
    total_ = total;
    clock_ = c.clock_hz;
    accel_ = c.accel / (clock_ * clock_);
    accel_f_ = static_cast<float>(accel_);
    accel2_f_ = static_cast<float>(2 * accel_);
    half_inverse_ = static_cast<float>(0.5 / accel_);
    // Klipper's junction deviation: corner_speed^2 * (sqrt(2) - 1) / accel
    const double corner = c.corner_speed / clock_;
    corner_ = static_cast<float>(corner * corner * (std::sqrt(2.0) - 1));  // deviation * accel
    loaded_ = done_ = first_ = size_ = ready_ = 0;
    have_previous_ = false;
    entry2_ = 0;
    time_ = x_ = position_ = 0;
    phase_ = 3;
    last_phase_ = 2;
    steps_ = used_ = 0;
}

void MotionSource::refill() {
    const float clock = static_cast<float>(clock_), corner = corner_, accel2 = accel2_f_;
    const uint32_t known = size_;  // these were in the last pass too
    while (size_ < kWindow && loaded_ < total_) {
        const Move& m = moves_[loaded_++ % count_];
        const float length = std::sqrt(m.dx * m.dx + m.dy * m.dy);
        if (length < 1e-6f || m.speed <= 0) continue;
        Block& b = block(size_++);
        const float speed = m.speed / clock, scale = 1 / length;
        b = {length, m.dx * scale, m.dy * scale, m.dx, speed * speed, 0, 0};
        if (have_previous_) {
            const float dot = b.ux * prev_ux_ + b.uy * prev_uy_;
            float limit = std::min(prev_speed2_, b.speed2);
            if (dot < 0.999999f) {
                const float half = std::sqrt(std::max(0.0f, 0.5f * (1 + dot)));
                limit = std::min(limit, half < 1e-4f ? 0.0f : corner * half / (1 - half));
            }
            b.max_entry2 = limit;
        }
        have_previous_ = true;
        prev_ux_ = b.ux;
        prev_uy_ = b.uy;
        prev_speed2_ = b.speed2;
    }
    // Work backwards from a stop at the end of the window.
    float exit2 = 0;
    for (uint32_t i = size_; i-- > 0;) {
        Block& b = block(i);
        exit2 = std::min(b.max_entry2, exit2 + accel2 * b.length);
        // If this speed is the same as last time, so is every one before it.
        if (i < known && exit2 == b.entry2) break;
        b.entry2 = exit2;
    }
    ready_ = loaded_ < total_ ? std::min(size_, kGroup) : size_;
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
    ++done_;

    // Floats are accurate enough for short moves. Up to 2,000 microsteps, they put some
    // steps 1 us off. Longer moves need planning less often, so doubles cost little.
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
        const int64_t gap = position_ * kOne + dir_ * (kOne / 2) - x_;  // to the first step
        const int64_t ahead = std::max<int64_t>(0, dir_ * gap);
        if (short_) {
            per_step_ = std::fabs(b.ux);
            ds_f_ = 1 / per_step_;
            s_first_f_ = static_cast<float>(static_cast<uint32_t>(ahead)) * (1 / float(kOne)) * ds_f_;
            phase_start_f_ = 0;
        } else {
            ds_ = 1 / std::fabs(b.ux);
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
                out.first = slowing ? p.length - first : first;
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
    if (done_.load(std::memory_order_relaxed)) return false;
    uint32_t head = head_.load(std::memory_order_relaxed);
    while (head - tail_.load(std::memory_order_acquire) < kSize) {
        if (!source.next(slots_[head % kSize])) {
            done_.store(true, std::memory_order_release);
            return false;
        }
        head_.store(++head, std::memory_order_release);
    }
    return true;
}

StepRun to_run(const QuadPacket& p) {
    constexpr double kOne = 4294967296.0;
    const double whole = std::floor(p.t0);
    const uint64_t low = static_cast<uint64_t>(whole) & 0xffffffffu;
    return {low << 32 | static_cast<uint64_t>((p.t0 - whole) * kOne),
            static_cast<uint64_t>(p.gap * kOne), static_cast<int64_t>(p.add * kOne),
            p.count, p.dir > 0 ? 1u : 0u};
}

void Packer::begin(const Move* moves, uint32_t count, uint32_t total, const MotionConfig& c,
                   uint32_t packet_overhead) {
    source_.begin(moves, count, total, c);
    queue_ = nullptr;
    reset(c, packet_overhead);
}

void Packer::begin(SpanQueue& queue, const MotionConfig& c, uint32_t packet_overhead) {
    queue_ = &queue;
    reset(c, packet_overhead);
}

void Packer::reset(const MotionConfig& c, uint32_t packet_overhead) {
    span_ = {};
    index_ = clamped_ = 0;
    guess_ = 1;
    overhead_ = packet_overhead;
    tolerance_ = c.tolerance;
    min_gap_ = c.min_gap;
    max_count_ = c.max_count;
    half_gap_limit_ = c.half_gap_limit;
    last_ = 0;
    max_packet_time_ = c.max_packet_time;
    limit_ = static_cast<int32_t>(tolerance_);
    min_period_ = static_cast<int32_t>(min_gap_);
    longest_ = static_cast<int32_t>(std::min<double>(max_packet_time_, 1 << 28));
    when_ = 0;
    any_ = have_next_time_ = false;
    times_start_ = times_count_ = 0;
}

bool Packer::load() {
    if (index_ < span_.count) return true;
    index_ = 0;
    if (queue_ ? queue_->pop(span_) : source_.next(span_)) return true;
    span_.count = 0;
    return false;
}

// Start from twice the size that worked last time.
uint32_t Packer::first_guess() const {
    return std::min({guess_ * 2, max_count_, span_.count - index_});
}

// Behind schedule. Each packet adds overhead, so one-step packets may never catch
// up. Use a bigger one while it would still end late.
void Packer::catch_up(LinearPacket& out) {
    const uint32_t most = std::min(max_count_, span_.count - index_);
    uint32_t n = 1;
    while (n * 2 <= most && last_ + overhead_ + min_gap_ * (n * 2) >
                                span_.time(index_ + n * 2 - 1)) {
        n *= 2;
    }
    clamped_ += n;
    out = {n, static_cast<uint32_t>(min_gap_), span_.dir};
    last_ += overhead_ + min_gap_ * n;
    advance(n);
    guess_ = n;
}

bool Packer::next_linear(LinearPacket& out) {
    if (!load()) return false;
    for (uint32_t n = first_guess();; n /= 2) {
        const double end = span_.time(index_ + n - 1);
        double period = std::floor((end - last_ - overhead_) / n + 0.5);
        bool good = period >= min_gap_;
        if (n > 1 && good) {
            // Use the times as rounded for PIO, so rounding counts as error too.
            const double limit = half_gap_limit_ ? std::min(tolerance_, 0.5 * period) : tolerance_;
            const uint32_t points[] = {0, n / 4, n / 2, n - 1 - n / 4, n - 1};
            for (uint32_t i : points) {
                const double actual = last_ + overhead_ + period * (i + 1);
                if (std::fabs(actual - span_.time(index_ + i)) > limit) {
                    good = false;
                    break;
                }
            }
        }
        if (!good && n > 1) continue;
        if (!good) {
            catch_up(out);
            return true;
        }
        out = {n, static_cast<uint32_t>(period), span_.dir};
        last_ += overhead_ + period * n;
        index_ += n;
        guess_ = n;
        return true;
    }
}

bool Packer::next_quad(QuadPacket& out) {
    if (!load()) return false;
    double t0 = span_.time(index_);
    if (any_ && t0 < last_ + min_gap_) {  // too close to the last step: move this one only
        t0 = last_ + min_gap_;
        ++clamped_;
        out = {t0, 0, 0, 1, span_.dir};
        last_ = t0;
        ++index_;
        return true;
    }
    for (uint32_t n = first_guess();; n /= 2) {
        double gap = 0, add = 0;
        const uint32_t last = n - 1;
        bool good = true;
        if (n > 1) {
            const double end = span_.time(index_ + last) - t0;
            const uint32_t mid = last / 2;
            gap = end / last;
            if (mid) {  // pass through the first, middle and last steps
                const double half = (span_.time(index_ + mid) - t0) / mid;
                add = 2 * (gap - half) / (last - mid);
                gap = half - add * (mid - 1) * 0.5;
            }
            good = gap >= min_gap_ && gap + add * (last - 1) >= min_gap_;
            if (good && n > 3) {
                const double limit = half_gap_limit_ ? std::min(tolerance_, 0.5 * end / last) : tolerance_;
                const uint32_t points[] = {1, (last + 3) / 4, last - (last + 3) / 4, last - 1};
                for (uint32_t i : points) {
                    const double at = t0 + gap * i + add * i * (i - 1.0) * 0.5;
                    if (std::fabs(at - span_.time(index_ + i)) > limit) {
                        good = false;
                        break;
                    }
                }
            }
        }
        if (!good) continue;  // n == 1 is always good
        out = {t0, gap, add, n, span_.dir};
        last_ = t0 + gap * last + add * last * (last - 1.0) * 0.5;
        any_ = true;
        index_ += n;
        guess_ = n;
        return true;
    }
}

int64_t Packer::next_time() {
    if (!have_next_time_) {
        next_time_ = span_.fast ? span_.from_cycles + static_cast<int32_t>(span_.offset(index_))
                                : static_cast<int64_t>(span_.time(index_));
        have_next_time_ = true;
    }
    return next_time_;
}

int32_t Packer::error_limit(int32_t gap) const {
    return half_gap_limit_ ? std::min(limit_, gap / 2) : limit_;
}

namespace {
// The whole-number periods that keep every step so far within its limit.
struct Periods {
    int32_t low, high;
    // Step k (1 = first) must be within `limit` of time t. Multiplies to see
    // whether each bound changes, and divides only if it does.
    bool add(int32_t k, int32_t t, int32_t limit) {
        if (limit <= 0) return false;
        int32_t lo = low, hi = high;
        if (static_cast<int64_t>(lo) * k < t - limit) lo = (t - limit + k - 1) / k;
        if (static_cast<int64_t>(hi) * k > t + limit) hi = (t + limit) / k;
        if (lo > hi) return false;
        low = lo;
        high = hi;
        return true;
    }
};
}  // namespace

bool Packer::next_merged(LinearPacket& out) {
    if (!load()) return false;
    const int dir = span_.dir;
    // Whole cycles. Times below are relative to this, so 32 bits are enough.
    const int64_t base = when_ + overhead_;
    const int64_t wait = next_time() - base;
    if (wait > (1 << 28)) {  // a very long wait gets its own packet
        out = {1, static_cast<uint32_t>(std::min<int64_t>(wait, 4000000000)), dir};
        when_ = base + out.period;
        last_ = static_cast<double>(when_);
        advance(1);
        return true;
    }
    int32_t origin = 0;  // start of a fast span
    const auto time_of = [&](uint32_t i) {
        return span_.fast ? origin + static_cast<int32_t>(span_.offset(i))
                          : static_cast<int32_t>(static_cast<int64_t>(span_.time(i)) - base);
    };

    const int32_t longest = longest_;
    Periods periods{min_period_, 1 << 29};
    int32_t previous = -static_cast<int32_t>(overhead_);
    uint32_t n = 0, piece = std::max<uint32_t>(1, guess_), largest = 1, spans = 0;
    bool shrinking = false;

    while (n < max_count_) {
        // A span from another move joins the packet if the direction is the same.
        // The limit on spans means a packet never depends on how many are queued.
        if (index_ >= span_.count && ++spans > kMaxSpans) break;
        if (!load() || span_.dir != dir) break;
        const int64_t start = next_time() - base;
        if (n && start > longest) break;
        const int32_t first = static_cast<int32_t>(start);
        if (span_.fast) origin = static_cast<int32_t>(span_.from_cycles - base);
        const uint32_t most = std::min(span_.count - index_, max_count_ - n);

        if (span_.step_time > 0) {
            // Constant speed: the error changes in a straight line, so only the first
            // and last steps matter. Work out how far the packet can go.
            if (!periods.add(n + 1, first, error_limit(first - previous))) break;
            uint32_t m = most;
            int32_t last = first;
            if (m > 1) {
                const float gap = span_.step_time;
                const int32_t limit = error_limit(static_cast<int32_t>(gap));
                const auto shorten = [&m](float steps) {
                    if (steps < static_cast<float>(m)) m = steps < 1 ? 1 : static_cast<uint32_t>(steps);
                };
                // `first` before the periods it would have had if this speed had
                // started at step 0. Whole numbers, so nothing is lost here.
                const int64_t low_lead = int64_t(periods.low) * (n + 1) - first - limit;
                const int64_t high_lead = int64_t(periods.high) * (n + 1) - first + limit;
                const float low_slope = static_cast<float>(periods.low) - gap;
                const float high_slope = gap - static_cast<float>(periods.high);
                if (low_slope > 0) shorten(1 - static_cast<float>(low_lead) / low_slope);
                if (high_slope > 0) shorten(1 + static_cast<float>(high_lead) / high_slope);
                if (static_cast<float>(first) + gap * static_cast<float>(m - 1) >
                    static_cast<float>(longest)) {
                    shorten(1 + static_cast<float>(std::max<int32_t>(0, longest - first)) / gap);
                }
                // Rounding to a whole period can make it slightly shorter.
                for (; m > 1; m -= 1 + m / 16) {
                    last = time_of(index_ + m - 1);
                    if (periods.add(n + m, last, limit)) break;
                }
                if (m <= 1) {
                    m = 1;
                    last = first;
                }
            }
            n += m;
            largest = std::max(largest, std::min<uint32_t>(m, 64));
            advance(m);
            previous = last;
            if (m < most) break;  // it cannot go any further
            continue;
        }

        // Speeding up or slowing down. If the next step can't join, nothing longer can.
        // This needs no new step time, and the next packet starts with this step.
        Periods with_first = periods;
        if (!with_first.add(n + 1, first, error_limit(first - previous))) break;

        // Add pieces short enough to be nearly straight.
        uint32_t m = std::min(piece, most);
        int32_t last = first;
        while (m > 1) {
            last = time_of(index_ + m - 1);
            if (last <= longest) {
                int32_t bend = 0;
                if (m > 2) {
                    const int32_t mid = static_cast<int32_t>(m - 1) / 2;
                    const int32_t straight = first + static_cast<int32_t>(
                        int64_t(last - first) * mid / static_cast<int32_t>(m - 1));
                    const int32_t at = time_of(index_ + mid);
                    bend = at > straight ? at - straight : straight - at;
                }
                if (bend * 4 <= limit_) {
                    // The bend is close to its largest near the middle, so add a margin.
                    const int32_t gap = (last - first) / static_cast<int32_t>(m - 1);
                    const int32_t limit = error_limit(gap) - bend - bend / 4 - (bend ? 2 : 0);
                    Periods trial = periods;
                    if (trial.add(n + 1, first, limit) && trial.add(n + m, last, limit)) {
                        periods = trial;
                        break;
                    }
                }
            }
            m /= 2;
            shrinking = true;
            // Do not spend time chasing a few more steps for a long packet.
            if (m * 8 < n) m = 0;
        }
        if (m == 0) break;
        if (m == 1) {
            periods = with_first;
            last = first;
        }
        previous = last;
        n += m;
        largest = std::max(largest, m);
        advance(m);
        piece = shrinking ? m : m * 2;
    }

    if (n == 0) {
        catch_up(out);
        when_ = static_cast<int64_t>(last_);
        return true;
    }
    // End as close to the last step as possible, so errors do not carry over.
    const int32_t count = static_cast<int32_t>(n);
    const int32_t period = std::min(std::max((previous + count / 2) / count, periods.low),
                                    periods.high);
    out = {n, static_cast<uint32_t>(period), dir};
    when_ = base + int64_t(period) * count;
    last_ = static_cast<double>(when_);
    guess_ = std::min(largest, max_count_);
    return true;
}

void Packer::load_times() {
    if (times_start_ >= kTimes) {
        std::copy(times_ + times_start_, times_ + times_start_ + times_count_, times_);
        times_start_ = 0;
    }
    while (times_count_ < kTimes) {
        if (!load()) return;
        if (times_count_ && span_.dir != times_dir_) return;  // one direction per packet
        const double t = span_.time(index_);
        if (times_count_ && t - last_ > (1 << 28)) return;  // keeps the math in 32 bits
        times_dir_ = span_.dir;
        times_[times_start_ + times_count_++] =
            static_cast<uint32_t>(static_cast<uint64_t>(std::max(0.0, t)));
        ++index_;
    }
}

// With this `add`, find how many steps fit. Step j must satisfy
//   early_j <= interval * j + add * j * (j - 1) / 2 <= t_j
Packer::Reach Packer::reach(int32_t add, uint32_t n) const {
    const uint32_t* t = times_ + times_start_;
    const uint32_t base = static_cast<uint32_t>(static_cast<uint64_t>(last_));
    const int32_t most_early = static_cast<int32_t>(tolerance_);
    int32_t low = 0, high = 0, sum = 0, previous = 0;
    // The steps that set the two bounds, for working out which `add` to try next.
    int32_t low_j = 1, low_time = 0, high_j = 1, high_time = 0;
    for (int32_t j = 1; j <= static_cast<int32_t>(n); ++j) {
        const int32_t at = static_cast<int32_t>(t[j - 1] - base);
        int32_t early = (at - previous) / 2;
        if (early > most_early) early = most_early;
        if (early < 0) early = 0;
        const int32_t from = at - early;
        previous = at;
        if (j == 1) {
            low = low_time = from;
            high = high_time = at;
            continue;
        }
        sum += add * (j - 1);
        // Multiply to see whether a bound changes. Divide only if it does.
        if (low * j + sum < from) {
            const int32_t need = from - sum;
            const int32_t value = need > 0 ? (need + j - 1) / j : need / j;
            if (value > high) {
                return {static_cast<uint32_t>(j - 1), high, 1,
                        2 * (double(from) / j - double(high_time) / high_j) / (j - high_j)};
            }
            low = value;
            low_j = j;
            low_time = from;
        }
        if (high * j + sum > at) {
            const int32_t room = at - sum;
            const int32_t value = room >= 0 ? room / j : -((-room + j - 1) / j);
            if (value < low) {
                // If this same step set `low`, only whole-number rounding is in the way.
                const double limit = low_j == j ? 32767.0
                    : 2 * (double(at) / j - double(low_time) / low_j) / (j - low_j);
                return {static_cast<uint32_t>(j - 1), high, -1, limit};
            }
            high = value;
            high_j = j;
            high_time = at;
        }
    }
    return {n, high, 0, 0};
}

bool Packer::next_int(IntPacket& out) {
    load_times();
    if (times_count_ == 0) return false;
    const uint32_t base = static_cast<uint32_t>(static_cast<uint64_t>(last_));
    const int32_t first = static_cast<int32_t>(times_[times_start_] - base);
    const int32_t shortest = static_cast<int32_t>(min_gap_);
    const uint32_t n = std::min({times_count_, max_count_, kTimes});

    uint32_t count = 1;
    int32_t add = 0, interval = first;
    if (first < shortest) {
        interval = shortest;  // too close to the last step, so delay this one
        ++clamped_;
    } else if (n > 1 && first < (1 << 28)) {
        // Narrow the range of `add`, using the two steps that conflicted each time.
        int32_t add_low = -32768, add_high = 32767, test = 0;
        Reach best{0, 0, 0, 0}, zero{0, 0, 0, 0};
        int32_t best_add = 0;
        for (;;) {
            const Reach r = reach(test, n);
            if (test == 0) zero = r;
            if (r.count > best.count) {
                best = r;
                best_add = test;
            }
            if (r.side == 0) break;
            if (r.side > 0) {
                add_low = test + 1;
                if (r.limit > add_low) add_low = static_cast<int32_t>(std::min(40000.0, std::floor(r.limit)));
            } else {
                add_high = test - 1;
                if (r.limit < add_high) add_high = static_cast<int32_t>(std::max(-40000.0, std::ceil(r.limit)));
            }
            if (add_low > add_high) break;
            test = add_low + (add_high - add_low) / 2;
        }
        // Like Klipper, use a constant interval if it covers nearly as many steps.
        if (zero.count + zero.count / 16 >= best.count) {
            best = zero;
            best_add = 0;
        }
        count = best.count;
        add = best_add;
        interval = best.interval;
        while (count > 1 && (interval < shortest ||
                             interval + add * static_cast<int32_t>(count - 1) < shortest)) {
            count /= 2;
        }
        if (count == 1) {
            add = 0;
            interval = first;
        }
    }
    out = {static_cast<uint32_t>(interval), static_cast<int16_t>(add),
           static_cast<uint16_t>(count), times_dir_ > 0 ? 1u : 0u};
    last_ = std::floor(last_) + double(interval) * count + 0.5 * add * count * (count - 1.0);
    times_start_ += count;
    times_count_ -= count;
    return true;
}
