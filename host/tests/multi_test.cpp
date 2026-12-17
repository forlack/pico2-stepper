// Several axes together, tested against a simulated clock and output. The right time for
// every step is worked out here from the path's geometry, separately from the planner's
// step, span and packing code.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include "multi_axis.hpp"

#define CHECK(x) do { if (!(x)) { printf("FAIL line %d: %s  [%s]\n", __LINE__, #x, what.c_str()); exit(1); } } while (0)

constexpr double kClock = 150e6;
constexpr uint32_t kOverhead = 8;  // the same as multi/multi.pio
constexpr int64_t kMs = 150000;
static thread_local std::string what;

struct Step { double t; int dir; };  // cycles
using Output = std::vector<std::vector<Step>>;

static MotionConfig make_config(double accel, double limit_us, double corner) {
    MotionConfig c;
    c.accel = accel;
    c.corner_speed = corner;
    c.tolerance = limit_us * 150;
    c.max_count = 65535;
    return c;
}

// ---- The right answer ----

// Path time as a function of distance, from the speeds look-ahead chose. Each move starts
// at its planned time. Those are added up from floats, so they drift from an exact clock
// by up to 0.2 parts per million, but every axis uses the same ones.
class Reference {
public:
    Reference(const std::vector<AxisMove>& moves, uint32_t total, const MotionConfig& c)
        : moves_(moves), total_(total), accel_(c.accel / (c.clock_hz * c.clock_hz)) {
        static auto look = std::make_unique<LookAhead<kAxes>>();
        look->begin(moves.data(), moves.size(), total, c);
        PlannedMove plan;
        float d[kAxes];
        double s = 0, t = 0;
        int64_t planned = 0;
        while (look->next(plan, d)) {
            const double length = plan.length, v0 = plan.entry2, v1 = plan.end2;
            const double peak = std::max({std::min<double>(plan.speed2, accel_ * length + (v0 + v1) / 2), v0, v1});
            const double up = (peak - v0) / (2 * accel_), down = (peak - v1) / (2 * accel_);
            const double flat = std::max(0.0, length - up - down);
            for (auto [len, a, start] : {std::tuple{up, accel_, v0}, {flat, 0.0, peak}, {down, -accel_, peak}}) {
                if (len <= 0) continue;
                const double end = std::sqrt(std::max(0.0, start + 2 * a * len));
                const double time = 2 * len / (std::sqrt(start) + end);
                phases_.push_back({s, t, start, a, len, time});
                s += len;
                t += time;
            }
            // The phases can differ from the length by a rounding error.
            s = lengths_.empty() ? length : lengths_.back() + length;
            lengths_.push_back(s);
            planned += move_duration(plan, look->constants());
            CHECK(std::fabs(planned / kTimeUnit - t) < 30);  // 0.2 us. The most seen is 0.13
            t = planned / kTimeUnit;
        }
        end_s_ = s;
        end_t_ = t;
    }
    void stop_at(double t) {
        if (t >= end_t_) return;
        for (const Phase& p : phases_) {
            if (t > p.t + p.time) continue;
            const double v = std::max(0.0, std::sqrt(p.v2) + p.a * (t - p.t));
            stop_t_ = t;
            stop_v_ = v;
            stop_s_ = p.s + (std::sqrt(p.v2) + v) / 2 * (t - p.t);
            stopping_ = true;
            return;
        }
    }
    double end() const { return stopping_ ? std::min(end_s_, stop_s_ + stop_v_ * stop_v_ / (2 * accel_)) : end_s_; }
    double end_time() const { return stopping_ ? stop_t_ + stop_v_ / accel_ : end_t_; }
    double time(double s) const {
        if (stopping_ && s > stop_s_) {
            const double left = std::max(0.0, end() - s);  // backwards from the stop
            return stop_t_ + stop_v_ / accel_ - std::sqrt(2 * left / accel_);
        }
        size_t low = 0, high = phases_.size() - 1;
        while (low < high) {
            const size_t middle = (low + high + 1) / 2;
            if (phases_[middle].s <= s) low = middle;
            else high = middle - 1;
        }
        const Phase& p = phases_[low];
        const double x = std::min(std::max(0.0, s - p.s), p.length);
        if (p.a < 0) {  // backwards from the end, which is more accurate near a stop
            const double end2 = std::max(0.0, p.v2 + 2 * p.a * p.length), left = p.length - x;
            const double back = 2 * left / (std::sqrt(end2) + std::sqrt(end2 - 2 * p.a * left));
            return p.t + p.time - (left > 0 ? back : 0);
        }
        const double sum = std::sqrt(p.v2) + std::sqrt(std::max(0.0, p.v2 + 2 * p.a * x));
        return p.t + (sum > 0 ? 2 * x / sum : 0);
    }
    // Where each step of one axis is along the path: halfway between whole positions.
    struct Crossing { double s; int dir; double share; };  // share: axis distance / path distance
    double speed(double s) const {
        const double a = std::max(0.0, s - 1e-3), b = std::min(end(), s + 1e-3);
        const double t = time(b) - time(a);
        return t > 0 ? (b - a) / t : 0;
    }
    std::vector<Crossing> crossings(int axis) const {
        std::vector<Crossing> out;
        int64_t x = 0, at = 0;
        double s = 0;
        size_t planned = 0;
        for (uint32_t i = 0; i < total_; ++i) {
            const AxisMove& m = moves_[i % moves_.size()];
            double square = 0;
            for (float d : m.d) square += double(d) * d;
            if (std::sqrt(square) < 1e-6 || m.speed <= 0) continue;
            const double next_s = lengths_[planned++];
            const int64_t to_x = add_distance(x, m.d[axis]), to = nearest_step(to_x);
            const double one = double(int64_t(1) << kPositionBits);
            while (at != to) {
                const int dir = to > at ? 1 : -1;
                const double part = (at + 0.5 * dir - x / one) / ((to_x - x) / one);
                out.push_back({s + std::min(1.0, std::max(0.0, part)) * (next_s - s), dir,
                               std::fabs((to_x - x) / one) / (next_s - s)});
                at += dir;
            }
            x = to_x;
            s = next_s;
        }
        CHECK(planned == lengths_.size());
        return out;
    }

private:
    struct Phase { double s, t, v2, a, length, time; };
    const std::vector<AxisMove>& moves_;
    uint32_t total_;
    double accel_;
    std::vector<Phase> phases_;
    std::vector<double> lengths_;
    double end_s_ = 0, end_t_ = 0;
    bool stopping_ = false;
    double stop_t_ = 0, stop_v_ = 0, stop_s_ = 0;
};

// Checks every step of every axis: how many, which way, and when. Returns the worst
// error in us of any step that wasn't held up by the one before it.
//
// An axis that reverses just after a step has to take it straight back, which can be
// sooner than pulses are allowed. Only then may a step be late, and only by as much as
// the shortest gap needs. Adds those to `close`.
static double check_steps(const Output& out, const std::vector<AxisMove>& moves, uint32_t total,
                          const MotionConfig& c, double stop_time, uint32_t& close) {
    Reference ref(moves, total, c);
    if (stop_time > 0) ref.stop_at(stop_time);
    double worst = 0;
    for (size_t axis = 0; axis < out.size(); ++axis) {
        const auto want = ref.crossings(axis);
        size_t n = want.size();
        if (stop_time > 0) {
            n = 0;
            while (n < want.size() && want[n].s <= ref.end()) ++n;
        }
        // A step right at the end of the braking can go either way, from rounding.
        const size_t got = out[axis].size();
        if (got != n) {
            const size_t extra = std::max(got, n) - 1;
            if (!(stop_time > 0 && std::max(got, n) - std::min(got, n) == 1 &&
                  extra < want.size() && std::fabs(want[extra].s - ref.end()) < 0.01)) {
                printf("axis %zu: %zu steps, but there should be %zu. Path ends at %.4f, stop time %.1f\n",
                       axis, got, n, ref.end(), stop_time);
                for (size_t k = std::min(got, n); k < std::min(want.size(), std::min(got, n) + 3); ++k)
                    printf("  step %zu is at %.6f along the path\n", k, want[k].s);
                CHECK(false);
            }
        }
        double before = -1;
        bool was_held_up = false;
        for (size_t k = 0; k < std::min(got, n); ++k) {
            const Step& step = out[axis][k];
            const double ideal = ref.time(want[k].s), error = std::fabs(step.t - ideal);
            const double gap = before < 0 ? 1e18 : ideal - before;
            const double limit = std::min(c.tolerance, gap / 2 * 1.02);
            // Rounding is a tiny error in distance, so it's a bigger one in time when this
            // axis is slow. Over 60 seeds, the most past the limit was 0.0007 microsteps,
            // or 0.0039 while braking for Stop. Every axis shares the same planned times.
            const double left = ref.end() - want[k].s;
            const double axis_speed = ref.speed(want[k].s) * want[k].share;
            const double allowed = (stop_time > 0 && ideal >= stop_time ? 0.005 : 0.001) /
                                   std::max(axis_speed, 1e-12);
            const bool too_close = gap < c.min_gap + kOverhead + c.tolerance;
            close += too_close;
            // How late it is if it comes as soon as it can after the last step.
            const double soonest = k ? out[axis][k - 1].t + c.min_gap + kOverhead - ideal : -1e18;
            const bool held_up = step.t > ideal && soonest > limit && error <= soonest + 2 &&
                                 (too_close || was_held_up);
            was_held_up = held_up;
            if (held_up) {
                before = ideal;
                CHECK(step.dir == want[k].dir);
                continue;
            }
            if (step.dir != want[k].dir || error > limit + allowed) {
                printf("axis %zu step %zu of %zu: time %.1f, ideal %.1f, error %.2f us, limit %.2f us, "
                       "direction %d (should be %d), %.4f before the end, stop time %.1f\n", axis, k,
                       got, step.t, ideal, error / 150, limit / 150, step.dir, want[k].dir, left, stop_time);
                CHECK(false);
            }
            if (left > 2) worst = std::max(worst, error / 150);
            if (k) CHECK(step.t - out[axis][k - 1].t >= c.min_gap - 1);
            before = ideal;
        }
    }
    return worst;
}

// Checks that the axes stay on the path together, without knowing the planned speeds.
// Each step belongs to one exact place on the path, so in time order, those places must
// never go backwards by more than the timing limits allow. Returns the furthest that
// any axis is behind another, in microsteps along the path. Also finds the highest path
// acceleration, as a share of the limit.
static double check_path(const Output& out, const std::vector<AxisMove>& moves, uint32_t total,
                         const MotionConfig& c, double& worst_accel) {
    const Reference ref(moves, total, c);
    std::vector<std::pair<double, double>> along;  // time in seconds, distance
    double top = 0;
    for (const AxisMove& m : moves) top = std::max<double>(top, m.speed);
    for (size_t a = 0; a < out.size(); ++a) {
        const auto places = ref.crossings(a);
        CHECK(out[a].size() <= places.size());
        for (size_t k = 0; k < out[a].size(); ++k) {
            CHECK(out[a][k].dir == places[k].dir);
            along.push_back({out[a][k].t / kClock, places[k].s});
        }
    }
    std::sort(along.begin(), along.end());
    double furthest = 0, behind = 0;
    for (auto& [t, distance] : along) {
        behind = std::max(behind, furthest - distance);
        furthest = std::max(furthest, distance);
    }
    // Each can be early or late by the limit, or held up by the shortest gap.
    const double limit = c.tolerance / kClock;
    if (behind > 2 * (limit + 12e-6) * top + 0.05) {
        printf("an axis is %.3f microsteps behind (limit %.1f us, up to %.0f/s)\n", behind, limit * 1e6, top);
        CHECK(false);
    }
    const double window = 0.02, noise = 4 * (limit + 2e-6) * top / (window * window);
    size_t k = 0;
    const auto distance = [&](double t) {
        while (k + 1 < along.size() && along[k + 1].first <= t) ++k;
        while (k > 0 && along[k].first > t) --k;
        if (k + 1 >= along.size()) return along.back().second;
        const auto [t0, d0] = along[k];
        const auto [t1, d1] = along[k + 1];
        return d0 + (t1 > t0 ? (d1 - d0) * (t - t0) / (t1 - t0) : 0);
    };
    // Only where steps are close together, so that reading between them is accurate.
    const auto dense = [&](double t) {
        distance(t);
        return k + 1 < along.size() && along[k + 1].first - along[k].first < 0.0005;
    };
    if (along.size() > 2) {
        for (double t = along[0].first + window; t + window < along.back().first; t += window / 2) {
            if (!dense(t - window) || !dense(t) || !dense(t + window)) continue;
            const double a = (distance(t + window) - 2 * distance(t) + distance(t - window)) / (window * window);
            worst_accel = std::max(worst_accel, (std::fabs(a) - noise) / c.accel);
        }
    }
    return behind;
}

// ---- Simulated output ----

struct Options {
    int axes = 2;
    int64_t queue = 20 * kMs, commit = 5 * kMs;
    int64_t stop_at = -1;       // milliseconds
    bool live = false;
    int per_ms = 1000, every_ms = 1;
    int starve_axis = -1;       // stop packing this axis
    int64_t starve_at = 0;      // after this many milliseconds
    uint32_t seed = 1;
};

struct Result {
    std::vector<Output> segments;
    double stop_time = 0, stop_delay = 0;
    bool underrun = false;
    double halt_time = 0;
    uint32_t packets = 0, waits = 0;
    int64_t longest_wait = 0;
    size_t stopped_in = 0;
    uint32_t late = 0;
};

static MultiAxis& planner(int axes) {
    static std::unique_ptr<MultiAxis> list[kAxes + 1];
    if (!list[axes]) list[axes] = std::make_unique<MultiAxis>(axes, kOverhead);
    return *list[axes];
}

// Adds a packet's steps to the output. `at` is the schedule time so far.
static void play(const MultiAxis::Packet& p, int64_t& at, std::vector<Step>& out, Result& r) {
    CHECK(p.period >= 900 && p.when == at);
    at += kOverhead;
    if (p.count == 0) {
        at += p.period;
        ++r.waits;
        r.longest_wait = std::max<int64_t>(r.longest_wait, p.period);
    }
    for (uint32_t i = 0; i < p.count; ++i) {
        at += p.period;
        out.push_back({double(at), p.forward ? 1 : -1});
    }
    ++r.packets;
}

// Refills every millisecond. A packet is sent when less than 5 ms is left for its axis,
// and can't be taken back after that.
static Result simulate(const std::vector<AxisMove>& moves, uint32_t total, const MotionConfig& c,
                       const Options& o) {
    MultiAxis& p = planner(o.axes);
    Result r;
    if (o.live) p.begin_live(c);
    else p.begin(moves.data(), moves.size(), total, c);
    p.set_queue(o.queue);
    std::vector<int64_t> committed(o.axes);
    std::vector<int64_t> position(o.axes);
    bool running = false;
    int64_t start = 0, first_waiting = 0;
    uint32_t next = 0;
    const uint32_t any = MultiAxis::kAnyJob;
    for (int64_t ms = 0;; ++ms) {
        CHECK(ms < 5000000);
        const int64_t now = ms * kMs;
        if (o.live && ms % o.every_ms == 0 && !p.finished()) {
            for (int i = 0; i < o.per_ms && next < total; ++i) {
                if (!p.waiting()) first_waiting = ms;
                if (!p.add(moves[next % moves.size()])) break;
                ++next;
            }
            if (next == total) p.finish();
        }
        if (running && p.segment_done()) {
            bool played = true;
            for (int64_t t : committed) played = played && t <= now - start;
            if (played) running = false;
            if (played && (!o.live || (p.finished() && !p.waiting()))) break;
        }
        if (!running) {
            if (!o.live) {
                if (!r.segments.empty()) break;
            } else if (!p.waiting()) {
                if (p.finished()) break;
                continue;
            } else if (!p.finished() && ms - first_waiting < 100 && p.waiting() < 256) {
                continue;
            } else {
                p.start_segment();
            }
            r.segments.emplace_back(o.axes);
            running = true;
            start = now;
            std::fill(committed.begin(), committed.end(), 0);
            p.set_played(0);
            while (p.work()) {}
        }
        const int64_t at = now - start;
        if (ms == o.stop_at) {
            p.stop();
            r.stop_time = p.stop_time();
            r.stop_delay = (r.stop_time - at) / kClock;
            r.stopped_in = r.segments.size();
            CHECK(!p.add({{1, 0, 0, 0}, 1000}));
        }
        p.set_played(at);
        const bool starving = o.starve_axis >= 0 && ms >= o.starve_at;
        while (p.work(starving ? any & ~(1u << o.starve_axis) : any)) {}
        for (int a = 0; a < o.axes && !r.underrun; ++a) {
            if (!p.axis_done(a) && committed[a] < at && at > 0) r.underrun = true;
            while (const auto* packet = committed[a] < at + o.commit ? p.next_to_send(a) : nullptr) {
                play(*packet, committed[a], r.segments.back()[a], r);
                position[a] += packet->forward ? packet->count : -int64_t(packet->count);
                p.sent(a);
            }
        }
        if (r.underrun) {  // every axis must stop at once
            p.cancel();
            r.halt_time = double(at);
            for (auto& axis : r.segments.back()) {
                while (!axis.empty() && axis.back().t > double(at)) axis.pop_back();
            }
            CHECK(p.segment_done() && !p.work());
            return r;
        }
    }
    CHECK(!p.waiting());
    CHECK(!r.stopped_in || r.segments.size() == r.stopped_in);  // nothing starts after Stop
    for (int a = 0; a < o.axes; ++a) {
        CHECK(p.position(a) == position[a]);
        r.late += p.late_steps(a);
    }
    return r;
}

// ---- Jobs ----

static std::vector<AxisMove> make_moves(std::mt19937& g, int kind, int axes) {
    const auto uniform = [&](double a, double b) { return float(std::uniform_real_distribution<>(a, b)(g)); };
    std::vector<AxisMove> moves;
    const auto add = [&](std::initializer_list<float> d, float speed) {
        AxisMove m{{0, 0, 0, 0}, speed};
        int i = 0;
        for (float v : d) if (i < axes) m.d[i++] = v;
        moves.push_back(m);
    };
    switch (kind) {
        case 0: {  // a circle
            const double radius = uniform(100, 900), piece = uniform(2, 20);
            const int n = int(2 * M_PI * radius / piece) + 3;
            const float speed = uniform(1000, 16000);
            for (int i = 0; i < n; ++i) {
                const double a = 2 * M_PI * i / n, b = 2 * M_PI * (i + 1) / n;
                add({float(radius * (cos(b) - cos(a))), float(radius * (sin(b) - sin(a))), 0.05f, 0.7f}, speed);
            }
            break;
        }
        case 1:  // short random moves
            for (int i = 0; i < 600; ++i) add({uniform(-30, 30), uniform(-30, 30), uniform(-2, 2), uniform(0, 20)}, uniform(500, 16000));
            break;
        case 2:  // long random moves
            for (int i = 0; i < 12; ++i) add({uniform(-4000, 4000), uniform(-4000, 4000), uniform(-50, 50), uniform(0, 900)}, uniform(2000, 16000));
            break;
        case 3:  // one axis at a time, so the others are idle for a long time
            for (int i = 0; i < 10; ++i) {
                const int n = 1 + g() % 300;
                const int axis = g() % axes;
                for (int k = 0; k < n; ++k) {
                    AxisMove m{{0, 0, 0, 0}, uniform(1000, 12000)};
                    m.d[axis] = uniform(1, 40);
                    moves.push_back(m);
                }
            }
            break;
        case 4:  // reversals and right angles
            for (int i = 0; i < 80; ++i) {
                const float l = float(int(uniform(1, 200)));
                if (i % 3 == 0) add({l, 0, 0, 1}, 12000);
                else if (i % 3 == 1) add({0, i % 2 ? l : -l, 0, 1}, 12000);
                else add({-l, 0, 1, 1}, 12000);
            }
            break;
        default:  // tiny moves, many under a microstep
            for (int i = 0; i < 4000; ++i) add({uniform(0, 1.5), uniform(-0.1, 0.1), 0.001f, 0.2f}, uniform(4000, 16000));
    }
    return moves;
}

static Output only_output(const Result& r) {
    CHECK(r.segments.size() == 1);
    return r.segments[0];
}

// ---- Stop must drop every live move it doesn't need ----

static void test_live_stop() {
    const MotionConfig c = make_config(60000, 10, 400);
    enum Case { AtRest, InPlanned, InLookAhead, QueueDone };
    for (const Case which : {AtRest, InPlanned, InLookAhead, QueueDone}) {
        what = "live stop case " + std::to_string(which);
        MultiAxis& p = planner(2);
        p.begin_live(c);
        p.set_queue(20 * kMs);
        // Moves of 5 ms can stop within those planned. Moves of 0.5 ms can't: braking
        // from this speed takes longer than has been planned.
        const bool slow = which == InPlanned || which == QueueDone;
        const AxisMove move{{slow ? 5.f : 8.f, 0, 0, 0}, slow ? 1000.f : 16000.f};
        const int count = which == QueueDone ? 8 : 200;
        for (int i = 0; i < count; ++i) CHECK(p.add(move));
        CHECK(p.segment_done() && !p.work());  // nothing starts until it's told to
        std::vector<int64_t> at(2);
        std::vector<Step> steps;
        Result r;
        const auto run = [&](int64_t until) {
            for (int64_t now = 0; now <= until && !p.segment_done(); now += kMs) {
                p.set_played(now);
                while (p.work()) {}
                for (int a = 0; a < 2; ++a) {
                    while (const auto* q = at[a] < now + 5 * kMs ? p.next_to_send(a) : nullptr) {
                        play(*q, at[a], steps, r);
                        p.sent(a);
                    }
                }
            }
        };
        if (which != AtRest) {
            p.start_segment();
            run(which == InLookAhead ? 100 * kMs : 25 * kMs);
            CHECK(!p.segment_done());
        }
        if (which == QueueDone) {  // these would be for the next segment
            CHECK(!p.waiting());
            for (int i = 0; i < 5; ++i) CHECK(p.add(move));
        }
        CHECK(p.waiting());
        p.stop();
        CHECK((p.waiting() > 0) == (which == InLookAhead));
        CHECK(!p.add(move));
        if (which != AtRest) run(10000 * kMs);
        CHECK(p.segment_done() && !p.waiting() && !p.work());
    }
    printf("Stop dropped the unused live moves in all 4 cases\n");
}

// ---- Stop must leave a finished axis alone, even if it shortens the planned moves ----

static void test_finished_axis() {
    const MotionConfig c = make_config(240000, 10, 400);
    // The second axis only moves at the start, and the end is many short, slow moves.
    std::vector<AxisMove> moves{{{20, 20, 0, 0}, 1000}};
    for (int i = 0; i < 100; ++i) moves.push_back({{0.5, 0, 0, 0}, 1000});
    Options o;
    const double length = Reference(moves, moves.size(), c).end_time() / kMs;
    int stops = 0;
    for (o.queue = 10 * kMs; o.queue <= 100 * kMs; o.queue += 10 * kMs) {
        for (o.stop_at = 0; o.stop_at < length; ++o.stop_at) {
            what = "finished axis, stop at " + std::to_string(o.stop_at);
            const Result r = simulate(moves, moves.size(), c, o);
            CHECK(!r.underrun && r.segments.size() == 1);
            if (!r.stopped_in) continue;  // it had already finished
            uint32_t close = 0;
            check_steps(r.segments[0], moves, moves.size(), c, r.stop_time, close);
            ++stops;
        }
    }
    printf("%d stops around the end of one axis's motion were right\n", stops);
    CHECK(stops >= 780);
}

// ---- Either core, in any order, must make the same packets ----

struct Sent { uint32_t count, period; bool forward; };
static bool operator==(const Sent& a, const Sent& b) {
    return a.count == b.count && a.period == b.period && (a.forward == b.forward || !a.count);
}

static void test_threads(std::mt19937& g) {
    int stops = 0, by_thread[2]{}, shared = 0;
    for (int run = 0; run < 240; ++run) {
        const int axes = 2 + g() % 3, kind = g() % 6;
        const auto moves = make_moves(g, kind, axes);
        const uint32_t total = moves.size();
        const MotionConfig c = make_config(std::vector<double>{20000, 60000, 240000}[g() % 3],
                                           std::vector<double>{2, 5, 10, 25}[g() % 4], 400);
        // Dynamic, or fixed with look-ahead and axes 0 and 2 on the first thread.
        const bool fixed = run % 3 == 2, stop = run % 2;
        const uint32_t masks[2] = {fixed ? 0b0101u | MultiAxis::kLookAheadJob : MultiAxis::kAnyJob,
                                   fixed ? 0b1010u : MultiAxis::kAnyJob};
        what = "threads " + std::to_string(run) + " kind " + std::to_string(kind) + " axes " +
               std::to_string(axes) + (fixed ? " fixed" : " dynamic") + (stop ? " stop" : "");
        MultiAxis& p = planner(axes);

        std::vector<std::vector<Sent>> one(axes);
        p.begin(moves.data(), total, total, c);
        p.set_queue(INT64_MAX / 4);
        while (!p.segment_done()) {
            while (p.work()) {}
            for (int a = 0; a < axes; ++a) {
                while (const auto* q = p.next_to_send(a)) {
                    one[a].push_back({q->count, q->period, q->forward});
                    p.sent(a);
                }
            }
        }

        std::vector<std::vector<Sent>> two(axes);
        Output out(axes);
        std::vector<int64_t> at(axes);
        Result r;
        p.begin(moves.data(), total, total, c);
        p.set_queue(INT64_MAX / 4);
        std::atomic<bool> finished{false};
        std::atomic<int> jobs[2]{};
        std::vector<std::thread> cores;
        const unsigned seed = g();
        for (int core = 0; core < 2; ++core) {
            cores.emplace_back([&, core] {
                what = "core " + std::to_string(core);
                std::mt19937 random(seed + core);
                while (!finished) {
                    if (p.work(masks[core])) jobs[core]++;
                    else std::this_thread::yield();
                    if (random() % 16 == 0) std::this_thread::sleep_for(std::chrono::microseconds(random() % 30));
                }
            });
        }
        // This thread is the output. It keeps the axes within a few milliseconds.
        std::mt19937 random(seed + 2);
        const int64_t length = [&] { Reference ref(moves, total, c); return int64_t(ref.end_time()); }();
        const int64_t stop_after = stop ? std::uniform_int_distribution<int64_t>(0, length)(random) : INT64_MAX;
        bool stopped = false;
        int64_t clock = 0;
        while (!p.segment_done()) {
            bool caught_up = true;
            for (int a = 0; a < axes; ++a) {
                while (at[a] < clock + 5 * kMs) {
                    const auto* q = p.next_to_send(a);
                    if (!q) {
                        caught_up = caught_up && p.axis_done(a);
                        break;
                    }
                    two[a].push_back({q->count, q->period, q->forward});
                    play(*q, at[a], out[a], r);
                    p.sent(a);
                }
            }
            if (caught_up) clock += random() % kMs;
            else std::this_thread::yield();
            if (clock >= stop_after && !stopped) {
                stopped = true;
                ++stops;
                p.stop();
            }
        }
        finished = true;
        for (auto& t : cores) t.join();
        uint32_t late = 0, close = 0;
        for (int a = 0; a < axes; ++a) late += p.late_steps(a);
        if (!stopped) {
            for (int a = 0; a < axes; ++a) CHECK(one[a] == two[a]);
        }
        check_steps(out, moves, total, c, stopped ? double(p.stop_time()) : 0, close);
        CHECK(late <= 2 * close);
        by_thread[0] += jobs[0];
        by_thread[1] += jobs[1];
        shared += !fixed && jobs[0] && jobs[1];
    }
    printf("threads: 240 runs matched one core or were checked after Stop (%d stops). Jobs by "
           "thread: %d and %d. Both did some in %d dynamic runs\n", stops, by_thread[0], by_thread[1], shared);
    CHECK(stops > 60 && shared > 80);
}

int main(int argc, char** argv) {
    std::mt19937 g(argc > 1 ? std::atoi(argv[1]) : 11);
    test_live_stop();
    test_finished_axis();

    // Every step of every axis, with and without Stop.
    int runs = 0, stops = 0, early = 0;
    double worst = 0, furthest = 0, worst_accel = 0, longest_stop = 0;
    int64_t longest_wait = 0;
    uint64_t steps = 0, waits = 0, late = 0, all_close = 0;
    for (int i = 0; i < 240; ++i) {
        const int kind = i % 6;
        Options o;
        o.axes = 2 + (i / 6) % 3;
        o.queue = std::vector<int64_t>{10, 20, 100}[g() % 3] * kMs;
        const auto moves = make_moves(g, kind, o.axes);
        const uint32_t total = moves.size();
        MotionConfig c = make_config(std::vector<double>{20000, 60000, 240000}[g() % 3],
                                     std::vector<double>{2, 5, 10, 25}[g() % 4],
                                     std::vector<double>{0, 400, 1500}[g() % 3]);
        // Every other run, axes with different microsteps per mm.
        if (i % 2) for (float& w : c.weight) w = float(std::uniform_real_distribution<>(0.25, 4)(g));
        const std::string name = "run " + std::to_string(i) + " kind " + std::to_string(kind) +
                                 " axes " + std::to_string(o.axes) + " accel " + std::to_string(int(c.accel)) +
                                 " limit " + std::to_string(int(c.tolerance / 150));
        what = name;
        const Result full = simulate(moves, total, c, o);
        CHECK(!full.underrun);
        const Output out = only_output(full);
        uint32_t close = 0;
        worst = std::max(worst, check_steps(out, moves, total, c, 0, close));
        CHECK(full.late <= 2 * close);
        late += full.late;
        all_close += close;
        if (i < 120) furthest = std::max(furthest, check_path(out, moves, total, c, worst_accel));
        for (const auto& axis : out) steps += axis.size();
        waits += full.waits;
        longest_wait = std::max(longest_wait, full.longest_wait);
        ++runs;

        const double length = Reference(moves, total, c).end_time() / kMs;
        for (int k = 0; k < 6; ++k) {
            o.stop_at = int64_t(std::uniform_real_distribution<>(0, length + 5)(g));
            what = name + " stop at " + std::to_string(o.stop_at) + " ms";
            const Result r = simulate(moves, total, c, o);
            CHECK(!r.underrun);
            if (!r.stopped_in) continue;  // it had already finished
            const Output stopped = only_output(r);
            close = 0;
            worst = std::max(worst, check_steps(stopped, moves, total, c, r.stop_time, close));
            CHECK(r.late <= 2 * close);
            if (i < 60) furthest = std::max(furthest, check_path(stopped, moves, total, c, worst_accel));
            if (r.stop_time > 0) longest_stop = std::max(longest_stop, r.stop_delay);
            size_t a = 0, b = 0;
            for (const auto& axis : out) a += axis.size();
            for (const auto& axis : stopped) b += axis.size();
            early += b < a;
            ++stops;
        }
    }
    printf("%d runs (%llu steps) and %d stops (%d cut the job short), every step checked\n", runs,
           (unsigned long long)steps, stops, early);
    printf("  worst timing error %.2f us (limit up to 25), furthest an axis gets behind %.2f microsteps, "
           "%llu waits up to %.1f ms, braking starts within %.1f ms\n", worst, furthest,
           (unsigned long long)waits, longest_wait / 150e3, longest_stop * 1e3);
    printf("  %llu steps came too soon after the last one, and %llu of them were delayed for it\n",
           (unsigned long long)all_close, (unsigned long long)late);
    CHECK(early > stops / 2 && waits > 1000 && longest_wait <= 10 * kMs && longest_stop < 0.0175);

    // Live moves at different rates, with and without Stop.
    int live = 0, stalled = 0, live_stops = 0;
    for (int i = 0; i < 180; ++i) {
        Options o;
        o.live = true;
        o.axes = 2 + i % 3;
        o.per_ms = std::vector<int>{1, 3, 1000}[g() % 3];
        o.every_ms = std::vector<int>{1, 4, 25, 60}[g() % 4];
        const auto moves = make_moves(g, i % 6, o.axes);
        const MotionConfig c = make_config(std::vector<double>{20000, 60000, 240000}[g() % 3], 10, 400);
        for (int k = 0; k < 3; ++k) {
            o.stop_at = k ? int64_t(100 + g() % 3000) : -1;
            what = "live " + std::to_string(i) + " stop at " + std::to_string(o.stop_at);
            const Result r = simulate(moves, moves.size(), c, o);
            CHECK(!r.underrun);
            // Join the segments, with a rest in between.
            Output all(o.axes);
            double offset = 0;
            for (const auto& segment : r.segments) {
                double end = offset;
                for (int a = 0; a < o.axes; ++a) {
                    for (const Step& s : segment[a]) {
                        all[a].push_back({s.t + offset, s.dir});
                        end = std::max(end, s.t + offset);
                    }
                }
                offset = end + kClock / 2;
            }
            furthest = std::max(furthest, check_path(all, moves, moves.size(), c, worst_accel));
            if (k) {
                live_stops += r.stopped_in > 0;
            } else {
                ++live;
                stalled += r.segments.size() > 1;
                Reference ref(moves, moves.size(), c);
                for (int a = 0; a < o.axes; ++a) {
                    const auto want = ref.crossings(a);
                    CHECK(all[a].size() == want.size());
                    for (size_t n = 0; n < want.size(); ++n) CHECK(all[a][n].dir == want[n].dir);
                }
            }
        }
    }
    printf("live: %d runs (%d stalled and restarted) and %d stops. Furthest an axis gets behind %.2f "
           "microsteps, highest path acceleration %.3f of the limit\n", live, stalled, live_stops,
           furthest, worst_accel);
    CHECK(stalled > 20 && live_stops > 80 && worst_accel < 1.05);

    // If one axis runs out, every axis must stop at that moment.
    int underruns = 0;
    for (int i = 0; i < 60; ++i) {
        Options o;
        o.axes = 2 + i % 3;
        o.starve_axis = g() % o.axes;
        const auto moves = make_moves(g, i % 5, o.axes);
        const MotionConfig c = make_config(60000, 10, 400);
        o.starve_at = int64_t(Reference(moves, moves.size(), c).end_time() / kMs * 0.3);
        what = "underrun " + std::to_string(i) + " axis " + std::to_string(o.starve_axis);
        const Result r = simulate(moves, moves.size(), c, o);
        if (!r.underrun) continue;  // that axis had already finished
        ++underruns;
        for (const auto& axis : r.segments.back()) CHECK(axis.empty() || axis.back().t <= r.halt_time);
        double ignored = 0;
        check_path(r.segments.back(), moves, moves.size(), c, ignored);
    }
    printf("%d underruns stopped every axis at the same moment\n", underruns);
    CHECK(underruns > 40);

    test_threads(g);
    printf("several-axis tests passed\n");
}
