#include "motion.hpp"

#include <algorithm>
#include <cmath>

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
    any_ = false;
    a2_.begin(c, packet_overhead);
    times_start_ = times_count_ = 0;
}

bool Packer::load() {
    if (index_ < span_.count) return true;
    index_ = 0;
    if (queue_ ? queue_->next(span_) : source_.next(span_)) return true;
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
    index_ += n;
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

bool Packer::next_merged(LinearPacket& out) {
    if (!(queue_ ? a2_.next(*queue_, out) : a2_.next(source_, out))) return false;
    last_ = static_cast<double>(a2_.when());
    clamped_ = a2_.late();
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
