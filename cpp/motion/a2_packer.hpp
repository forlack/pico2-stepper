#pragma once
// A2 packing, shared by the motor firmware and the benchmark.
#include <cstdint>

#include "path.hpp"

// A: evenly spaced steps. The first comes one period (plus overhead) after the last step.
struct LinearPacket { uint32_t count, period; int dir; };

// A ramp down to a stop from one step, for one axis only (a step is one unit of path).
class StopRamp {
public:
    // Step `index` of `from` still happens on time. Braking starts within one step of it,
    // and ends on a whole microstep. accel is in steps per cycle squared.
    void begin(const Span& from, uint32_t index, double accel);
    void clear() { count_ = next_ = 0; }
    bool next(Span& out);
    uint32_t steps() const;

private:
    Span spans_[2]{};
    uint32_t count_ = 0, next_ = 0;
};

// A2: evenly spaced steps that can cross from one move into the next. Each packet
// covers as many steps as it can while every step stays within the timing limit.
// Source is anything with bool next(Span&): MotionSource, or a queue filled by it.
class A2Packer {
public:
    static constexpr uint32_t kMaxSpans = 128;  // most new spans in one packet
    // A packet can take one more span at the start, and one that doesn't fit.
    static constexpr uint32_t kSpansNeeded = kMaxSpans + 2;
    static_assert(kSpansNeeded < SpanQueue::kSize / 2);

    void begin(const MotionConfig& config, uint32_t packet_overhead);
    template <class Source> bool next(Source& source, LinearPacket& out);

    // Where packing has got to, just before a packet. `span` and `index` are its first step.
    struct Mark {
        Span span;
        uint32_t index, late;
        int64_t when, last_ideal;
    };
    template <class Source> bool mark(Source& source, Mark& out) {  // false if no steps are left
        if (!load(source)) return false;
        out = {span_, index_, late_, when_, last_ideal_};
        return true;
    }
    // Takes back every packet since the mark. The steps that were in them are dropped
    // too, so the next ones must come from a StopRamp.
    void rewind(const Mark& mark);
    bool empty() const { return index_ >= span_.count; }  // needs another span

    // For several axes, where an axis can have nothing to do for a while.
    template <class Source> bool load_step(Source& source) { return load(source); }
    int64_t step_time() { return next_time(); }  // ideal time of the next step. Not if empty()
    uint32_t index() const { return index_; }    // steps already used from the newest span
    // Output does nothing for `cycles`, plus the usual packet overhead.
    void wait(uint32_t cycles) { when_ = last_ideal_ = when_ + overhead_ + cycles; }
    // Takes back packets, and drops the span. Unlike rewind(), the same steps can come
    // again from a source that has been moved back to match.
    void restore(int64_t when, int64_t last_ideal, uint32_t late);
    int64_t last_ideal() const { return last_ideal_; }

    int64_t when() const { return when_; }   // scheduled time of the newest step
    uint32_t late() const { return late_; }  // steps delayed to keep min_gap

private:
    template <class Source> bool load(Source& source) {
        if (index_ < span_.count) return true;
        index_ = 0;
        have_next_time_ = false;
        if (source.next(span_)) return true;
        span_.count = 0;
        return false;
    }
    int64_t next_time();  // time of the next step, worked out only once
    void advance(uint32_t n) { index_ += n; have_next_time_ = false; }
    int32_t error_limit(int32_t gap) const;
    void catch_up(LinearPacket& out);

    Span span_{};
    uint32_t index_ = 0, guess_ = 1, late_ = 0, overhead_ = 0, max_count_ = 512;
    int32_t limit_ = 0, min_period_ = 0, longest_ = 0;
    int64_t next_time_ = 0, when_ = 0;
    int64_t last_ideal_ = 0;  // ideal time of the newest step
    bool half_gap_limit_ = true, have_next_time_ = false;
};
