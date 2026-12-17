#pragma once
// The packing code itself. Only include this in a .cpp file that uses a new kind of source.
#include <algorithm>

#include "a2_packer.hpp"

// The whole-number periods that keep every step so far within its limit.
struct A2Periods {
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
    A2Periods periods{min_period_, 1 << 29};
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
        A2Periods with_first = periods;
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
                    A2Periods trial = periods;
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
