// Joined moves, tested against a simulated clock, queue and output.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <memory>
#include <mutex>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include "path_planner.hpp"

#define CHECK(x) do { if (!(x)) { printf("FAIL line %d: %s  [%s]\n", __LINE__, #x, what.c_str()); exit(1); } } while (0)

constexpr double kClock = 150e6;
constexpr uint32_t kOverhead = 4, kMinPeriod = 900;
constexpr int64_t kMs = 150000;
static std::string what;

struct Line { int32_t steps; double speed; };
struct Step { double t; int dir; };  // t in seconds
struct Result {
    std::vector<std::vector<Step>> segments;
    int64_t position = 0;
    uint32_t packets = 0, added = 0;
    bool stopped = false;
    double stop_delay = 0;  // seconds from Stop to the last step
};

struct Options {
    double accel = 50000, limit_us = 10;
    int64_t queue = 20 * kMs;
    int per_ms = 1000;      // most moves added each time
    int every_ms = 1;       // milliseconds between times
    double quiet = 0;       // chance per millisecond that moves stop arriving for a while
    int quiet_ms = 0;
    int64_t stop_at = -1;   // milliseconds. -1 = never
    int start_ms = 100;     // after the first move arrives
    uint32_t seed = 1;
};

// Copies what the motor firmware does: 1 ms refills, and packets are only sent to the
// hardware when less than 5 ms is left there. Those can't be taken back.
static Result simulate(const std::vector<Line>& lines, const Options& o) {
    static auto planner = std::make_unique<PathPlanner>(uint32_t(kClock), kOverhead);
    PathPlanner& p = *planner;
    p.begin(o.accel, o.limit_us, kMinPeriod);
    struct Queued { Packet packet; bool forward; PathPlanner::Mark mark; };
    std::deque<Queued> ring;
    std::mt19937 random(o.seed);
    Result r;
    size_t next_line = 0;
    int64_t now = 0, start = 0, committed = 0, queued = 0, out_position = 0, stop_time = 0;
    uint64_t out_steps = 0;
    int quiet = 0;
    int64_t first_waiting = 0;
    double step_time = 0;  // schedule time of the newest step sent, in cycles
    bool running = false;

    for (int64_t ms = 0;; ++ms) {
        CHECK(ms < 10000000);
        now = ms * kMs;
        // Host
        if (quiet > 0) --quiet;
        else if (o.quiet > 0 && std::uniform_real_distribution<>(0, 1)(random) < o.quiet) quiet = o.quiet_ms;
        if (!quiet && !p.finished() && ms % o.every_ms == 0) {
            for (int i = 0; i < o.per_ms && next_line < lines.size(); ++i) {
                if (!p.waiting()) first_waiting = ms;
                if (!p.add(lines[next_line].steps, lines[next_line].speed)) break;
                ++next_line;
                ++r.added;
            }
            if (next_line == lines.size()) p.finish();
        }
        // Stop
        if (ms == o.stop_at) {
            r.stopped = true;
            stop_time = now;
            if (!ring.empty()) {
                const auto mark = ring.front().mark;
                for (const auto& q : ring) queued -= int64_t(q.packet.count) * q.packet.period_cycles + kOverhead;
                ring.clear();
                p.stop(mark);
            } else {
                p.stop(p.mark());
            }
            CHECK(!p.add(10, 1000) && p.free_moves() == 0);
        }
        // Refill
        const int64_t played = running ? now - start : 0;
        if (running && !p.segment_active() && ring.empty() && played >= committed) running = false;
        if (!running && p.waiting() && (p.finished() || !p.free_moves() ||
                                        ms - first_waiting >= o.start_ms)) {
            p.start_segment();
            running = true;
            start = now;
            committed = queued = 0;
            step_time = 0;
            r.segments.emplace_back();
        }
        if (running) {
            const int64_t at = now - start;
            while (p.segment_active() && queued < at + o.queue && ring.size() < 128) {
                if (p.needs_feed()) {
                    p.feed_one();
                    continue;
                }
                const auto mark = p.mark();
                Queued q{{}, false, mark};
                if (!p.next(q.packet, q.forward)) break;
                CHECK(mark.valid && q.packet.count >= 1 && q.packet.period_cycles >= kMinPeriod);
                queued += int64_t(q.packet.count) * q.packet.period_cycles + kOverhead;
                ring.push_back(q);
                ++r.packets;
            }
            while (!ring.empty() && committed < at + 5 * kMs) {
                // If the output had already run dry, the motor would have stopped dead.
                CHECK(committed == 0 || committed >= at);
                const Queued q = ring.front();
                ring.pop_front();
                step_time += kOverhead;
                for (uint32_t i = 0; i < q.packet.count; ++i) {
                    step_time += q.packet.period_cycles;
                    r.segments.back().push_back({step_time / kClock, q.forward ? 1 : -1});
                }
                committed += int64_t(q.packet.count) * q.packet.period_cycles + kOverhead;
                out_position += q.forward ? q.packet.count : -int64_t(q.packet.count);
                out_steps += q.packet.count;
                if (r.stopped) r.stop_delay = (start + step_time - stop_time) / kClock;
            }
        } else if (p.finished() && !p.waiting()) {
            break;
        }
    }
    CHECK(p.position() == out_position && p.planned_steps() == out_steps && p.late_steps() == 0);
    r.position = out_position;
    return r;
}

// Checks each segment starts and ends at rest, and never accelerates too hard.
// Works from the output alone, knowing nothing about how it was planned.
static double check_motion(const Result& r, const Options& o, double top_speed) {
    double worst = 0;
    for (const auto& s : r.segments) {
        if (s.empty()) continue;
        const double limit = o.limit_us * 1e-6;
        const double unit = 1 / std::sqrt(o.accel);  // time from rest to the first step
        CHECK(s[0].t >= unit - limit - 1e-6);
        for (size_t i = 1; i < s.size(); ++i) {
            const double gap = s[i].t - s[i - 1].t;
            CHECK(gap > 0);
            // A reversal stops halfway through this gap.
            if (s[i].dir != s[i - 1].dir) CHECK(gap >= 2 * unit - 2 * limit - 1e-6);
            else CHECK(gap >= 1 / top_speed - 2 * limit - 1e-6);
        }
        if (s.size() >= 2 && s[s.size() - 2].dir == s.back().dir) {
            // Braking to a stop, these two steps are sqrt(3) - 1 = 0.73 units apart.
            CHECK(s.back().t - s[s.size() - 2].t >= 0.70 * unit - 2 * limit - 1e-6);
        }
        // Position when each step happens, halfway between whole microsteps.
        std::vector<double> x(s.size());
        double whole = 0;
        for (size_t i = 0; i < s.size(); ++i) {
            x[i] = whole + 0.5 * s[i].dir;
            whole += s[i].dir;
        }
        size_t k = 0;
        const auto at = [&](double t) {
            while (k + 1 < s.size() && s[k + 1].t <= t) ++k;
            while (k > 0 && s[k].t > t) --k;
            if (t <= s[0].t) return x[0] * std::max(0.0, t / s[0].t);
            if (k + 1 >= s.size()) return whole;
            return x[k] + (x[k + 1] - x[k]) * (t - s[k].t) / (s[k + 1].t - s[k].t);
        };
        const double window = 0.02;
        // Reading between steps can be wrong by up to about 0.5 steps at each point.
        const double noise = (4 * 0.5 + 4 * limit * top_speed) / (window * window);
        for (double t = window; t + window < s.back().t; t += window / 2) {
            const double a = (at(t + window) - 2 * at(t) + at(t - window)) / (window * window);
            worst = std::max(worst, std::fabs(a) / o.accel);
            CHECK(std::fabs(a) <= o.accel * 1.02 + noise);
        }
    }
    return worst;
}

static int64_t total(const std::vector<Line>& lines) {
    int64_t sum = 0;
    for (const auto& l : lines) sum += l.steps;
    return sum;
}

static double seconds(const Result& r) {
    CHECK(r.segments.size() == 1);
    return r.segments[0].back().t;
}

static std::vector<Line> random_lines(std::mt19937& g, int kind) {
    std::uniform_int_distribution<int> count(1, 900), small(1, 40), large(1, 6000);
    std::uniform_real_distribution<double> speed(500, 20000), chance(0, 1);
    std::vector<Line> lines;
    const int n = kind == 1 ? count(g) / 12 + 1 : count(g);
    int dir = 1;
    for (int i = 0; i < n; ++i) {
        if (chance(g) < (kind == 2 ? 0.5 : 0.03)) dir = -dir;
        lines.push_back({dir * (kind == 1 ? large(g) : small(g)), speed(g)});
    }
    return lines;
}

// Two cores as two threads, as in the motor firmware: one adds moves, feeds look-ahead
// and stops, and the other packs. A mutex stands in for the firmware's lock. There's no
// clock here, so this is about races, and whether the motion is right. Run it with
// -fsanitize=thread too.
static void test_two_cores(std::mt19937& g) {
    auto planner = std::make_unique<PathPlanner>(uint32_t(kClock), kOverhead);
    PathPlanner& p = *planner;
    int stops = 0, cancels = 0, segments = 0, waits = 0, early = 0;
    for (int run = 0; run < 600; ++run) {
        const auto lines = random_lines(g, run % 3);
        Options o;
        o.accel = std::vector<double>{5000, 20000, 50000, 200000}[g() % 4];
        o.limit_us = std::vector<double>{1, 2, 5, 10, 25}[g() % 5];
        const int kind = g() % 4;  // 0 and 1: to the end, 2: stop, 3: cancel, as in an underrun
        const uint32_t start_moves = std::vector<uint32_t>{1, 32}[g() % 2];
        const int keep = g() % 30;          // packets that haven't been sent
        const int trigger = g() % 200 + 1;  // packets made before the stop or cancel
        const unsigned seed = g();
        what = "two cores " + std::to_string(run) + " kind " + std::to_string(kind);

        std::mutex lock;
        struct Queued { Packet packet; bool forward; PathPlanner::Mark mark; };
        std::deque<Queued> ring;  // everything here is protected by the lock
        Result r;
        double step_time = 0;
        bool running = false, finished = false;
        int made = 0;
        int64_t sent_position = 0;
        uint64_t sent_steps = 0;
        const auto send = [&](size_t leave) {
            while (ring.size() > leave) {
                const Queued& q = ring.front();
                step_time += kOverhead;
                for (uint32_t i = 0; i < q.packet.count; ++i) {
                    step_time += q.packet.period_cycles;
                    r.segments.back().push_back({step_time / kClock, q.forward ? 1 : -1});
                }
                sent_position += q.forward ? q.packet.count : -int64_t(q.packet.count);
                sent_steps += q.packet.count;
                ring.pop_front();
            }
        };
        p.begin(o.accel, o.limit_us, kMinPeriod, true);

        std::thread packing([&] {
            std::mt19937 random(seed);
            for (;;) {
                {
                    std::lock_guard<std::mutex> guard(lock);
                    if (!running) {
                        if (p.waiting() && (p.finished() || p.waiting() >= start_moves)) {
                            p.start_segment();
                            running = true;
                            step_time = 0;
                            r.segments.emplace_back();
                        } else if (p.finished() && !p.waiting()) {
                            finished = true;
                            return;
                        }
                    }
                    if (running) {
                        for (int i = 0; i < 8 && p.segment_active(); ++i) {
                            if (!p.can_pack()) {
                                ++waits;
                                break;
                            }
                            Queued q{{}, false, p.mark(false)};
                            if (!p.next(q.packet, q.forward)) break;
                            CHECK(q.mark.valid && q.packet.period_cycles >= kMinPeriod);
                            ring.push_back(q);
                            if (++made == trigger && kind == 3) {
                                p.cancel();
                                finished = true;
                                return;
                            }
                        }
                        if (p.segment_active()) {
                            send(keep);
                        } else {
                            send(0);
                            running = false;
                        }
                    }
                }
                if (random() % 8 == 0) std::this_thread::sleep_for(std::chrono::microseconds(random() % 40));
                else std::this_thread::yield();
            }
        });

        // Core 0
        std::mt19937 random(seed + 1);
        size_t next_line = 0;
        bool stopped = false;
        for (;;) {
            {
                std::lock_guard<std::mutex> guard(lock);
                if (finished) break;
                if (!p.finished() && random() % 3) {
                    for (int i = random() % 40; i > 0 && next_line < lines.size(); --i) {
                        if (!p.add(lines[next_line].steps, lines[next_line].speed)) break;
                        ++next_line;
                    }
                    if (next_line == lines.size()) p.finish();
                }
                if (kind == 2 && !stopped && made >= trigger) {
                    stopped = true;
                    ++stops;
                    if (!running) {
                        p.cancel();
                    } else if (!ring.empty()) {
                        const auto mark = ring.front().mark;
                        ring.clear();
                        p.stop(mark);
                    } else {
                        p.stop(p.mark());
                    }
                }
            }
            for (int i = random() % 60; i > 0 && p.feed_ahead(); --i) {}
            if (random() % 8 == 0) std::this_thread::sleep_for(std::chrono::microseconds(random() % 40));
            else std::this_thread::yield();
        }
        packing.join();
        CHECK(!p.feed_ahead());
        if (kind == 3 && made >= trigger) {
            ++cancels;
            continue;  // it ends suddenly, so there's nothing more to check
        }
        CHECK(p.position() == sent_position && p.planned_steps() == sent_steps && !p.late_steps());
        check_motion(r, o, 20000);
        if (!stopped) CHECK(next_line == lines.size() && sent_position == total(lines));
        else early += sent_steps < [&] { uint64_t n = 0; for (auto& l : lines) n += std::abs(l.steps); return n; }();
        segments += r.segments.size();
    }
    printf("two cores: 600 runs, %d segments, %d stops (%d cut the job short), %d cancels, "
           "packing waited %d times\n", segments, stops, early, cancels, waits);
    CHECK(stops > 80 && early > 50 && cancels > 80 && waits > 100);
}

int main() {
    // Short lines must take as long as one long move, and not slow down at joins.
    for (int length : {4000, 80, 16, 8, 1}) {
        for (int distance : {4000, 40000}) {
            what = "join " + std::to_string(length) + " of " + std::to_string(distance);
            if (distance / length > 4000) continue;
            std::vector<Line> lines(distance / length, {length, 16000});
            Options o;
            const Result r = simulate(lines, o);
            CHECK(r.position == distance && r.added == lines.size());
            check_motion(r, o, 16000);
            const double ideal = distance / 16000.0 + 16000.0 / o.accel;
            printf("%5d steps in %4zu moves of %4d: %.4f s (ideal %.4f), %u packets\n", distance,
                   lines.size(), length, seconds(r), ideal, r.packets);
            // The window limits how fast very short moves can go: 256 steps of room to stop.
            if (length >= 16) CHECK(std::fabs(seconds(r) - ideal) < 0.011);
        }
    }

    // One move, one step, and reversals.
    for (auto lines : std::vector<std::vector<Line>>{
             {{1, 100}}, {{-1, 100}}, {{1, 100}, {-1, 100}}, {{25600, 6000}}, {{80, 16000}, {-80, 16000}},
             {{5, 20000}, {-5, 20000}, {5, 20000}}, {{100, 500}, {100, 20000}, {100, 500}},
             {{16000000, 150000}}}) {
        what = "simple " + std::to_string(lines[0].steps) + " x" + std::to_string(lines.size());
        Options o;
        const Result r = simulate(lines, o);
        CHECK(r.position == total(lines) && r.segments.size() == 1);
        double top = 0;
        for (auto& l : lines) top = std::max(top, l.speed);
        check_motion(r, o, top);
    }

    // Stop after the whole job has been packed, but not sent. It must still brake,
    // because the packets taken back include the ones that slow down.
    {
        what = "stop when fully packed";
        auto p = std::make_unique<PathPlanner>(uint32_t(kClock), kOverhead);
        for (int sent = 1; sent < 60; ++sent) {
            p->begin(50000, 10, kMinPeriod);
            CHECK(p->add(2000, 10000));
            p->finish();
            p->start_segment();
            Packet packet;
            bool forward;
            PathPlanner::Mark mark{};
            int n = 0;
            for (;; ++n) {
                while (p->needs_feed()) p->feed_one();
                const auto m = p->mark();
                if (n == sent) mark = m;
                if (!p->next(packet, forward)) break;
            }
            CHECK(!p->segment_active() && p->position() == 2000 && n >= 60);
            p->stop(mark);
            CHECK(p->segment_active());
            uint32_t last_period = 0;
            while (p->next(packet, forward)) last_period = packet.period_cycles;
            // From rest, the first step takes 1 / sqrt(accel). Two steps before a stop
            // are 0.73 of that apart.
            CHECK(p->position() <= 2000 && last_period >= 0.70 * kClock / std::sqrt(50000.0) - 3000);
        }
        // Stop with nothing taken back, at every point of a job made of short moves.
        for (int sent = 0; sent < 100; ++sent) {
            what = "stop with nothing queued, after " + std::to_string(sent);
            p->begin(50000, 10, kMinPeriod);
            for (int i = 0; i < 200; ++i) CHECK(p->add(10, 10000));
            p->finish();
            p->start_segment();
            Packet packet;
            bool forward;
            uint32_t last_period = 0;
            int n = 0;
            while (n < sent) {
                while (p->needs_feed()) p->feed_one();
                if (!p->next(packet, forward)) break;
                last_period = packet.period_cycles;
                ++n;
            }
            p->stop(p->mark());
            while (p->next(packet, forward)) last_period = packet.period_cycles;
            CHECK(p->position() <= 2000 && !p->segment_active());
            if (sent) CHECK(last_period >= 0.70 * kClock / std::sqrt(50000.0) - 3000);
            else CHECK(p->position() == 0);
        }
    }

    // Moves arriving at different rates, including stalls. All must be carried out.
    std::mt19937 g(5);
    int runs = 0, stalls = 0, stops = 0, stopped_early = 0;
    double worst_accel = 0, worst_stop = 0;
    for (int i = 0; i < 1500; ++i) {
        const auto lines = random_lines(g, i % 3);
        Options o;
        o.seed = i;
        o.accel = std::vector<double>{5000, 20000, 50000, 200000}[g() % 4];
        o.limit_us = std::vector<double>{1, 2, 5, 10, 25}[g() % 5];
        o.queue = std::vector<int64_t>{10, 20, 100}[g() % 3] * kMs;
        o.per_ms = std::vector<int>{1, 1, 3, 1000}[g() % 4];
        o.every_ms = std::vector<int>{1, 1, 5, 20}[g() % 4];
        if (g() % 2) {
            o.quiet = 0.02;
            o.quiet_ms = std::vector<int>{20, 100, 500}[g() % 3];
        }
        what = "run " + std::to_string(i) + " accel " + std::to_string(int(o.accel)) + " limit " +
               std::to_string(o.limit_us);
        const Result full = simulate(lines, o);
        CHECK(full.position == total(lines) && full.added == lines.size());
        worst_accel = std::max(worst_accel, check_motion(full, o, 20000));
        stalls += full.segments.size() > 1;
        ++runs;

        // The same again, with Stop at a random time.
        double length = 0;
        for (const auto& s : full.segments) if (!s.empty()) length += s.back().t;
        for (int k = 0; k < 4; ++k) {
            o.stop_at = int64_t(std::uniform_real_distribution<>(0, length * 1000 + 120)(g));
            what = "stop " + std::to_string(i) + " at " + std::to_string(o.stop_at) + " ms, accel " +
                   std::to_string(int(o.accel)) + " limit " + std::to_string(o.limit_us);
            const Result r = simulate(lines, o);
            worst_accel = std::max(worst_accel, check_motion(r, o, 20000));
            // 5 ms already sent, plus one packet of up to 10 ms (or one slow step),
            // plus braking and the last step.
            CHECK(r.stop_delay <= 0.017 + 20000 / o.accel + 2 / std::sqrt(o.accel) + 2 * 1e-3);
            worst_stop = std::max(worst_stop, r.stop_delay - 20000 / o.accel);
            stopped_early += r.position != total(lines) || r.segments.size() != full.segments.size();
            ++stops;
        }
    }
    printf("%d random runs (%d had stalls) and %d stops (%d cut the job short) passed\n", runs, stalls,
           stops, stopped_early);
    CHECK(stalls > 50 && stopped_early > stops / 3);
    test_two_cores(g);
    printf("path tests passed\n");
}
