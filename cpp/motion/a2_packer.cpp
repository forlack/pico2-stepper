#include "a2_packer.hpp"

#include <algorithm>
#include <cmath>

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

void A2Packer::rewind(const Mark& mark) {
    span_.count = index_ = 0;
    have_next_time_ = false;
    guess_ = 1;
    late_ = mark.late;
    when_ = mark.when;
    last_ideal_ = mark.last_ideal;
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

template <class Source>
bool A2Packer::next(Source& source, LinearPacket& out) {
    if (!load(source)) return false;
    const int dir = span_.dir;
    // Whole cycles. Times below are relative to this, so 32 bits are enough.
    const int64_t base = when_ + overhead_;
    const int64_t wait = next_time() - base;
    if (wait > (1 << 28)) {  // a very long wait gets its own packet
        out = {1, static_cast<uint32_t>(std::min<int64_t>(wait, 4000000000)), dir};
        when_ = last_ideal_ = base + out.period;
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
    // Using the last step's scheduled time would make the gap, and so the limit,
    // too small whenever that step was late.
    int32_t previous = static_cast<int32_t>(last_ideal_ - base);
    uint32_t n = 0, piece = std::max<uint32_t>(1, guess_), largest = 1, spans = 0;
    bool shrinking = false;

    while (n < max_count_) {
        // A span from another move joins the packet if the direction is the same.
        // The limit on spans means a packet never depends on how many are queued.
        if (index_ >= span_.count && ++spans > kMaxSpans) break;
        if (!load(source) || span_.dir != dir) break;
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
        return true;
    }
    // End as close to the last step as possible, so errors do not carry over.
    const int32_t count = static_cast<int32_t>(n);
    const int32_t period = std::min(std::max((previous + count / 2) / count, periods.low),
                                    periods.high);
    out = {n, static_cast<uint32_t>(period), dir};
    when_ = base + int64_t(period) * count;
    last_ideal_ = base + previous;
    guess_ = std::min(largest, max_count_);
    return true;
}

template bool A2Packer::next(MotionSource&, LinearPacket&);
template bool A2Packer::next(SpanQueue&, LinearPacket&);
template bool A2Packer::next(StopRamp&, LinearPacket&);
