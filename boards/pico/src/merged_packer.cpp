#include "merged_packer.hpp"

#include <algorithm>
#include <cmath>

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

void MergedPacker::begin(uint32_t steps, double start_speed, double speed, double accel,
                         double limit_us, uint32_t min_period_cycles) {
    limit_ = static_cast<int32_t>(limit_us * 1e-6 * clock_);
    min_period_ = static_cast<int32_t>(min_period_cycles);
    start_speed_ = start_speed;
    accel_ = accel;
    total_ = steps;
    index_ = phase_ = phase_count_ = late_ = 0;
    // Output starts one shortest period early. At high speed the first step is due
    // sooner than the generator can make it.
    last_ = -double(min_period_);
    guess_ = 1;

    phases_[0] = {0, 0, start_speed, start_speed, 0, 0, 0, 0};
    if (accel <= 0) {
        add_phase(steps, speed, 0);
    } else {
        // Short moves turn around before reaching full speed.
        const double v0_sq = start_speed * start_speed;
        const double peak = std::min(speed, std::sqrt(v0_sq + accel * steps));
        const double ramp = std::min(0.5 * steps, (peak * peak - v0_sq) / (2 * accel));
        add_phase(ramp, peak, accel);
        add_phase(steps - 2 * ramp, peak, 0);
        add_phase(ramp, start_speed, -accel);
    }
    phases_[phase_count_ - 1].end = total_;  // whatever the rounding
    while (phases_[phase_].end == 0) ++phase_;
    last_ideal_ = -step_time(0);  // as if the first step had a full gap before it
}

// Adds a phase after the last one. The first one starts from phases_[0]'s x0, v0 and t0.
void MergedPacker::add_phase(double length, double v1, double accel) {
    Phase& p = phases_[phase_count_];
    if (phase_count_) {
        const Phase& before = phases_[phase_count_ - 1];
        p.x0 = before.x1;
        p.v0 = before.v1;
        p.t0 = before.t1;
    }
    p.x1 = p.x0 + length;
    p.v1 = v1;
    p.accel = accel;
    p.t1 = p.t0 + 2 * length / (p.v0 + v1) * clock_;
    p.end = static_cast<uint32_t>(std::max(0.0, std::ceil(p.x1 - 0.5)));
    ++phase_count_;
}

const MergedPacker::Phase& MergedPacker::phase_at(double x) const {
    uint32_t i = 0;
    while (i + 1 < phase_count_ && x > phases_[i].x1) ++i;
    return phases_[i];
}

double MergedPacker::time_at(const Phase& p, double x) const {
    if (p.accel == 0) return p.t0 + (x - p.x0) / p.v0 * clock_;
    // Work from the slow end of the ramp, where this is most accurate.
    const bool slowing = p.accel < 0;
    const double s = std::max(0.0, slowing ? p.x1 - x : x - p.x0);
    const double v = slowing ? p.v1 : p.v0;
    const double t = 2 * s / (v + std::sqrt(v * v + 2 * std::fabs(p.accel) * s)) * clock_;
    return slowing ? p.t1 - t : p.t0 + t;
}

double MergedPacker::speed() const {
    const double x = index_ ? index_ - 0.5 : 0;
    const Phase& p = phase_at(x);
    return std::sqrt(std::max(0.0, p.v0 * p.v0 + 2 * p.accel * (x - p.x0)));
}

void MergedPacker::rewind(const Mark& mark) {
    index_ = mark.index;
    late_ = mark.late;
    last_ = mark.last;
    last_ideal_ = mark.last_ideal;
    phase_ = 0;  // next() moves on to the right one
    guess_ = 1;
}

uint32_t MergedPacker::decelerate_to_stop() {
    if (accel_ <= 0 || index_ == 0) {
        total_ = index_;
    } else if (index_ < total_) {
        const double x = index_ - 0.5, v = speed();
        const double brake = std::max(0.0, (v * v - start_speed_ * start_speed_) / (2 * accel_));
        const double end = std::ceil(x + brake);  // a whole step, so less than one step extra
        if (end < total_) {                       // otherwise it is already slowing down
            const double t = time_at(phase_at(x), x);
            total_ = static_cast<uint32_t>(end);
            phases_[0] = {x, 0, v, v, 0, t, 0, 0};
            phase_ = phase_count_ = 0;
            add_phase(end - x - brake, v, 0);
            add_phase(brake, start_speed_, -accel_);
            phases_[1].end = total_;
            guess_ = 1;
        }
    }
    return total_ - index_;
}

// Steps may be early or late, but never by more than half the gap between them.
int32_t MergedPacker::error_limit(int32_t gap) const { return std::min(limit_, gap / 2); }

// Behind schedule. Each packet adds overhead, so one-step packets may never catch
// up. Use a bigger one while it would still end late.
void MergedPacker::catch_up(Packet& out) {
    const uint32_t most = phases_[phase_].end - index_;
    uint32_t n = 1;
    while (n * 2 <= most && n < 512 &&
           last_ + overhead_ + double(min_period_) * (n * 2) > step_time(index_ + n * 2 - 1)) {
        n *= 2;
    }
    late_ += n;
    last_ideal_ = step_time(index_ + n - 1);
    out = {n, static_cast<uint32_t>(min_period_)};
    last_ += overhead_ + double(min_period_) * n;
    index_ += n;
    guess_ = n;
}

void MergedPacker::next(Packet& out) {
    const double base = last_ + overhead_;  // all times below are relative to this
    const int32_t longest = static_cast<int32_t>(kMaxPacketSeconds * clock_);
    Periods periods{min_period_, 1 << 30};
    // Ideal time of the step before. Using its scheduled time would make the gap,
    // and so the limit, too small whenever that step was late.
    int32_t previous = static_cast<int32_t>(last_ideal_ - base);
    uint32_t n = 0, piece = std::max<uint32_t>(1, guess_), largest = 1;
    bool shrinking = false;

    while (index_ < total_) {
        while (index_ >= phases_[phase_].end) ++phase_;
        const Phase& p = phases_[phase_];
        const double start = step_time(index_) - base;
        if (n && start > longest) break;
        const int32_t first = static_cast<int32_t>(start);
        const uint32_t most = p.end - index_;

        if (p.accel == 0) {
            // Constant speed: the error changes in a straight line, so only the first
            // and last steps matter. Work out how far the packet can go.
            const double gap = clock_ / p.v0;
            const int32_t limit = error_limit(static_cast<int32_t>(gap));
            if (!periods.add(n + 1, first, error_limit(first - previous))) break;
            uint32_t m = most;
            const auto shorten = [&m](double steps) {
                if (steps < m) m = steps < 1 ? 1 : static_cast<uint32_t>(steps);
            };
            // `first` before the periods it would have had if this speed had
            // started at step 0.
            const double low_lead = double(periods.low) * (n + 1) - first - limit;
            const double high_lead = double(periods.high) * (n + 1) - first + limit;
            const double low_slope = periods.low - gap, high_slope = gap - periods.high;
            if (low_slope > 0) shorten(1 - low_lead / low_slope);
            if (high_slope > 0) shorten(1 + high_lead / high_slope);
            shorten(1 + std::max<int32_t>(0, longest - first) / gap);
            // Rounding to a whole period can make it slightly shorter.
            int32_t last = first;
            for (; m > 1; m -= 1 + m / 16) {
                last = static_cast<int32_t>(start + gap * (m - 1));
                if (periods.add(n + m, last, limit)) break;
            }
            if (m <= 1) {
                m = 1;
                last = first;
            }
            n += m;
            index_ += m;
            largest = std::max(largest, std::min<uint32_t>(m, 64));
            previous = last;
            if (m < most) break;  // it cannot go any further
            continue;
        }

        // Speeding up or slowing down. If the next step can't join, nothing longer can.
        Periods with_first = periods;
        if (!with_first.add(n + 1, first, error_limit(first - previous))) break;

        // Add pieces short enough to be nearly straight.
        uint32_t m = std::min(piece, most);
        int32_t last = first;
        while (m > 1) {
            const double end = step_time(index_ + m - 1) - base;
            if (end <= longest) {
                last = static_cast<int32_t>(end);
                int32_t bend = 0;
                if (m > 2) {
                    const uint32_t mid = (m - 1) / 2;
                    const int32_t straight =
                        first + static_cast<int32_t>(int64_t(last - first) * mid / (m - 1));
                    bend = std::abs(static_cast<int32_t>(step_time(index_ + mid) - base) - straight);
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
        index_ += m;
        largest = std::max(largest, m);
        piece = shrinking ? m : m * 2;
    }

    if (n == 0) {
        catch_up(out);
        return;
    }
    // End as close to the last step as possible, so errors do not carry over.
    const int32_t count = static_cast<int32_t>(n);
    const int32_t period = std::min(std::max((previous + count / 2) / count, periods.low),
                                    periods.high);
    out = {n, static_cast<uint32_t>(period)};
    last_ = base + double(period) * count;
    last_ideal_ = base + previous;
    guess_ = largest;
}
