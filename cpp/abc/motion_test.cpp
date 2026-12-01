// PC tests for the shared planner and packing. Run with: ./build.sh test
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

#include "motion.hpp"

#define CHECK(x) do { if (!(x)) { printf("FAIL line %d: %s\n", __LINE__, #x); exit(1); } } while (0)

struct Result { uint32_t packets; double worst; uint32_t clamped; };

// Look-ahead on another thread, with random delays, must give the same packets.
static void test_two_cores(const std::vector<std::pair<std::string, std::vector<Move>>>& jobs) {
    static Span slots[SpanQueue::kSize];
    auto source = std::make_unique<MotionSource>();
    auto one = std::make_unique<Packer>(), two = std::make_unique<Packer>();
    SpanQueue queue;
    uint32_t packets = 0, waits = 0;
    for (auto& [name, moves] : jobs) {
        for (bool merged : {false, true}) {
            for (int delay : {0, 1, 2}) {  // none, slow look-ahead, slow packing
                MotionConfig config;
                config.tolerance = 1500;
                const uint32_t total = std::max<uint32_t>(3000, 2 * moves.size());
                one->begin(moves.data(), moves.size(), total, config, 4);
                source->begin(moves.data(), moves.size(), total, config);
                queue.begin(slots);
                two->begin(queue, config, 4);
                std::thread feeder([&, delay] {
                    std::mt19937 random(delay);
                    while (queue.feed(*source)) {
                        if (delay == 1) std::this_thread::sleep_for(std::chrono::microseconds(random() % 60));
                        else std::this_thread::yield();
                    }
                });
                std::mt19937 random(7);
                for (;;) {
                    while (!two->ready()) {
                        ++waits;
                        std::this_thread::yield();
                    }
                    LinearPacket a{}, b{};
                    const bool more = merged ? one->next_merged(a) : one->next_linear(a);
                    CHECK((merged ? two->next_merged(b) : two->next_linear(b)) == more);
                    if (!more) break;
                    CHECK(a.count == b.count && a.period == b.period && a.dir == b.dir);
                    ++packets;
                    if (delay == 2 && random() % 64 == 0) {
                        std::this_thread::sleep_for(std::chrono::microseconds(20));
                    }
                }
                feeder.join();
                CHECK(one->last_time() == two->last_time() && one->clamped() == two->clamped());
            }
        }
    }
    CHECK(waits > 0);  // otherwise it never tested packing catching up with look-ahead
    printf("two cores: %u packets matched one core (packing waited for spans %u times)\n", packets, waits);
}

// Step times for single moves, against a separate calculation in doubles. This covers
// the longest stretches that use float math, up to 100 ms and 1,024 microsteps.
static void test_float_times() {
    auto source = std::make_unique<MotionSource>();
    double worst[2]{}, longest = 0;  // [1] = steps that used floats
    uint32_t fast_steps = 0;
    for (double accel : {2000.0, 10000.0, 50000.0, 240000.0, 2e6, 2e7})
        for (double speed : {200.0, 2000.0, 16000.0, 100000.0, 1e6})
            for (int length : {1, 2, 7, 80, 200, 500, 1000, 1024, 1500, 2000, 2050, 5000}) {
                MotionConfig config;
                config.accel = accel;
                const Move move{float(length), 0, float(speed)};
                source->begin(&move, 1, 1, config);
                const double peak = std::min(speed, std::sqrt(accel * length));
                const double ramp = peak * peak / (2 * accel);
                const double total = 2 * peak / accel + (length - 2 * ramp) / peak;
                int i = 0;
                Span span;
                while (source->next(span)) {
                    if (span.fast) longest = std::max(longest, span.time(span.count - 1) - span.time(0));
                    for (uint32_t k = 0; k < span.count; ++k, ++i) {
                        const double x = i + 0.5, left = length - x;
                        const double want = x < ramp ? std::sqrt(2 * x / accel)
                                          : left < ramp ? total - std::sqrt(2 * left / accel)
                                          : peak / accel + (x - ramp) / peak;
                        worst[span.fast] = std::max(worst[span.fast], std::fabs(
                            span.time(k) / config.clock_hz - want) * 1e6);
                        fast_steps += span.fast;
                    }
                }
                CHECK(i == length);
            }
    printf("step times: worst error %.3f us with floats (%u steps, up to %.1f ms), %.3f us with doubles\n",
           worst[1], fast_steps, longest / 150e3, worst[0]);
    CHECK(worst[1] < 0.2 && worst[0] < 0.2 && longest > 50 * 150e3);
}

// X-only moves of any length, joined at speed. Each reversal comes from rest and goes
// back to rest, so its two steps are always 2 / sqrt(accel) apart.
static void test_reversals() {
    auto source = std::make_unique<MotionSource>();
    std::mt19937 random(3);
    double worst = 0;
    uint32_t reversals = 0;
    for (int k = 0; k < 1500; ++k) {
        MotionConfig config;
        config.accel = std::vector<double>{5000, 20000, 50000, 200000}[random() % 4];
        config.corner_speed = 0;
        std::vector<Move> moves;
        int dir = 1;
        for (int i = 0; i < 60; ++i) {
            if (random() % 4 == 0) dir = -dir;
            moves.push_back({float(dir * int(1 + random() % (k % 2 ? 40 : 6000))), 0,
                             float(500 + random() % 19500)});
        }
        for (bool live : {false, true}) {
            if (live) {
                source->begin_live(config);
                for (const Move& m : moves) CHECK(source->add(m));
            } else {
                source->begin(moves.data(), moves.size(), moves.size(), config);
            }
            Span span;
            double last = 0;
            int last_dir = 0;
            while (source->next(span)) {
                for (uint32_t i = 0; i < span.count; ++i) {
                    const double t = span.time(i) / config.clock_hz;
                    if (last_dir && span.dir != last_dir) {
                        worst = std::max(worst, std::fabs(t - last - 2 / std::sqrt(config.accel)) * 1e6);
                        ++reversals;
                    }
                    last = t;
                    last_dir = span.dir;
                }
            }
        }
    }
    printf("%u reversals, worst error %.3f us\n", reversals, worst);
    CHECK(worst < 0.2);
}

int main() {
    test_float_times();
    test_reversals();
    auto source = std::make_unique<MotionSource>();
    auto packer = std::make_unique<Packer>();
    std::vector<std::pair<std::string, std::vector<Move>>> jobs;
    for (float length : {80.f, 40.f, 16.f, 8.f, 1.f}) {
        jobs.push_back({"lines " + std::to_string(int(length)) + " steps", {{length, 0, 16000}}});
    }
    auto circle = [](double radius, double segment, float speed) {
        std::vector<Move> moves;
        const int n = int(std::lround(2 * M_PI * radius / segment));
        for (int i = 0; i < n; ++i) {
            const double a = 2 * M_PI * i / n, b = 2 * M_PI * (i + 1) / n;
            moves.push_back({float(radius * (std::cos(b) - std::cos(a))),
                             float(radius * (std::sin(b) - std::sin(a))), speed});
        }
        return moves;
    };
    jobs.push_back({"circle r10mm", circle(800, 16, 8000)});
    jobs.push_back({"circle r2mm", circle(160, 8, 4000)});
    jobs.push_back({"reversals 1mm", {{80, 0, 16000}, {-80, 0, 16000}}});
    jobs.push_back({"Y only, then X", {{0, 800, 16000}, {1, 0, 16000}}});
    std::mt19937 random(1);
    std::uniform_real_distribution<float> distance(-30, 30), speed(500, 16000);
    std::vector<Move> mixed;
    for (int i = 0; i < 1500; ++i) mixed.push_back({distance(random), distance(random), speed(random)});
    jobs.push_back({"random", mixed});

    printf("%-18s %6s %8s %8s %8s  %s\n", "job", "tol us", "steps", "A pkts", "B/C pkts",
           "worst packing error us (A, B/C), steps delayed (A, B/C)");
    for (auto& [name, moves] : jobs) {
        for (double tolerance_us : {2.0, 25.0}) {
            MotionConfig config;
            config.tolerance = tolerance_us * 150;
            const uint32_t total = std::max<uint32_t>(3000, 2 * moves.size());

            // Ideal times: in order, the right number of steps, the right end position.
            std::vector<double> ideal;
            std::vector<int> directions;
            double x = 0;
            for (uint32_t i = 0; i < total; ++i) x += moves[i % moves.size()].dx;
            source->begin(moves.data(), moves.size(), total, config);
            Span span;
            long position = 0;
            while (source->next(span)) {
                CHECK(span.count > 0);
                for (uint32_t i = 0; i < span.count; ++i) {
                    const double t = span.time(i);
                    CHECK(std::isfinite(t) && t <= source->end_time() + 1);
                    CHECK(ideal.empty() || t >= ideal.back() - 1);
                    ideal.push_back(t);
                    directions.push_back(span.dir);
                    position += span.dir;
                }
            }
            CHECK(position == long(std::floor(x + 0.5)));
            CHECK(source->moves_done() == total);

            // After a delayed step, the next ones may still be catching up.
            Result results[2];
            for (int quad = 0; quad < 2; ++quad) {
                const uint32_t overhead = quad ? 0 : 4;
                packer->begin(moves.data(), moves.size(), total, config, overhead);
                size_t k = 0;
                double worst = 0, last = 0;
                uint32_t packets = 0, before = 0;
                LinearPacket a;
                QuadPacket q;
                while (quad ? packer->next_quad(q) : packer->next_linear(a)) {
                    ++packets;
                    const uint32_t n = quad ? q.count : a.count;
                    const int dir = quad ? q.dir : a.dir;
                    CHECK(n >= 1 && n <= config.max_count && k + n <= ideal.size());
                    const double start = last;
                    const bool delayed = packer->clamped() != before;
                    before = packer->clamped();
                    StepRun run{};
                    if (quad) run = to_run(q);
                    for (uint32_t i = 0; i < n; ++i, ++k) {
                        double t;
                        if (quad) {
                            t = q.t0 + q.gap * i + q.add * i * (i - 1.0) / 2;
                            // The fixed-point version must agree to within a cycle.
                            const uint32_t fixed = uint32_t(run.time >> 32);
                            CHECK(std::abs(int32_t(fixed - uint32_t(uint64_t(t)))) <= 1);
                            run.time += run.gap;
                            run.gap += run.add;
                        } else {
                            t = start + overhead + double(a.period) * (i + 1);
                        }
                        CHECK(dir == directions[k]);
                        CHECK(k == 0 || t - last >= config.min_gap - 1);
                        if (!delayed) worst = std::max(worst, std::fabs(t - ideal[k]));
                        last = t;
                    }
                    CHECK(std::fabs(last - packer->last_time()) < 1);
                }
                CHECK(k == ideal.size());
                // Only a few points per packet are checked, so allow a little extra.
                CHECK(worst <= config.tolerance * 1.25 + 2);
                results[quad] = {packets, worst / 150, packer->clamped()};
            }
            printf("%-18s %6.0f %8zu %8u %8u  %.2f, %.2f   %u, %u\n", name.c_str(), tolerance_us,
                   ideal.size(), results[0].packets, results[1].packets, results[0].worst,
                   results[1].worst, results[0].clamped, results[1].clamped);
        }
    }

    // Short lines must not stop at every join: 16k steps/s with a 240k ramp.
    for (float length : {80.f, 8.f}) {
        const Move move{length, 0, 16000};
        const uint32_t total = uint32_t(48000 / length);
        source->begin(&move, 1, total, MotionConfig{});
        Span span;
        while (source->next(span)) {}
        CHECK(std::fabs(source->end_time() / 150e6 - (3 + 16000.0 / 240000)) < 0.001);
    }
    // One long move with big packets, as in the single-move speed test.
    for (uint32_t period : {6u, 10u, 36u, 150u, 1000u}) {
        MotionConfig config;
        const double speed = config.clock_hz / period;
        config.accel = speed * 50;
        config.min_gap = std::max(5u, period * 3 / 4);
        config.max_count = 65535;
        config.half_gap_limit = false;
        const Move move{float(speed * 0.2), 0, float(speed)};
        source->begin(&move, 1, 1, config);
        Span span;
        uint64_t want = 0;
        while (source->next(span)) want += span.count;
        for (int quad = 0; quad < 2; ++quad) {
            packer->begin(&move, 1, 1, config, quad ? 0 : 4);
            uint64_t steps = 0;
            uint32_t packets = 0;
            LinearPacket a;
            QuadPacket q;
            while (quad ? packer->next_quad(q) : packer->next_linear(a)) {
                steps += quad ? q.count : a.count;
                ++packets;
                if (!quad) CHECK(a.period >= config.min_gap);
            }
            CHECK(steps == want);
            CHECK(std::fabs(packer->last_time() - source->end_time()) < 0.01 * config.clock_hz);
            printf("single move, %4u cycles/step, %s: %llu steps, %u packets, %u delayed\n", period,
                   quad ? "B/C" : "A  ", (unsigned long long)steps, packets, packer->clamped());
        }
    }
    test_two_cores(jobs);
    printf("motion tests passed\n");
}
