#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>
#include <vector>

#include "planner.hpp"

#define CHECK(x) do { if (!(x)) { printf("FAIL line %d: %s\n", __LINE__, #x); exit(1); } } while (0)

constexpr uint32_t kClock = 150000000, kOverhead = 3, kMinPeriod = 900;

static double ideal_seconds(double n, const MotionParams& p) {
    if (p.accel <= 0) return n / p.speed;
    const double v0 = std::fmin(p.start_speed, p.speed);
    const double ramp = (p.speed * p.speed - v0 * v0) / (2 * p.accel);
    if (2 * ramp <= n) return 2 * (p.speed - v0) / p.accel + (n - 2 * ramp) / p.speed;
    return 2 * (std::sqrt(v0 * v0 + p.accel * n) - v0) / p.accel;
}

// Runs a move, optionally requesting a stop after some packets.
static Planner run(uint32_t steps, MotionParams p, int stop_after = -1) {
    p.merged = false;  // these check normal packing. A2 is the default
    Planner planner(kClock, kOverhead, kMinPeriod);
    planner.begin(steps, p);
    Packet packet;
    uint64_t sum = 0, cycles = 0;
    double before = planner.speed();
    int packets = 0;
    while (planner.next(packet)) {
        CHECK(packet.count >= 1 && packet.period_cycles >= kMinPeriod);
        // No packet may be faster than the speed limit (allow one clock cycle).
        CHECK(packet.period_cycles + 1.0 >= kClock / p.speed - 3);
        const double after = planner.speed();
        CHECK(after <= p.speed + 1e-6);
        CHECK(std::fabs(after * after - before * before) <= 2 * p.accel * packet.count * (1 + 1e-9) + 1e-3);
        before = after;
        sum += packet.count;
        cycles += uint64_t(packet.count) * packet.period_cycles + kOverhead;
        if (++packets == stop_after) planner.decelerate_to_stop();
    }
    CHECK(planner.done());
    CHECK(sum == planner.planned_steps() && cycles == planner.planned_cycles());
    if (stop_after < 0) CHECK(sum == steps);
    else CHECK(sum <= steps);
    // The move must finish at its start speed, within one step of braking.
    const double v0 = p.accel > 0 ? std::fmin(p.start_speed, p.speed) : p.speed;
    CHECK(planner.speed() * planner.speed() <= v0 * v0 + 2 * p.accel + 1e-3);
    return planner;
}

// Seconds to reach position x in a move of n steps, calculated separately from the packer.
static double ideal_time(double x, double n, const MotionParams& p) {
    const double v0 = std::fmin(p.start_speed, p.speed);
    if (p.accel <= 0) return x / p.speed;
    const double peak = std::fmin(p.speed, std::sqrt(v0 * v0 + p.accel * n));
    const double ramp = (peak * peak - v0 * v0) / (2 * p.accel);
    const auto ramp_time = [&](double s) {
        return (std::sqrt(v0 * v0 + 2 * p.accel * s) - v0) / p.accel;
    };
    if (x < ramp) return ramp_time(x);
    if (x <= n - ramp) return ramp_time(ramp) + (x - ramp) / peak;
    return ideal_seconds(n, p) - ramp_time(n - x);
}

struct Merged {
    uint32_t packets = 0, steps = 0, longest_steps = 0;
    double worst_us = 0, seconds = 0, fastest = 0;
};

// Rebuilds every step time from the A2 packets and checks it against the ideal.
// `extra` packets are made just before Stop, and then taken back.
static Merged run_merged(uint32_t steps, MotionParams p, int stop_after = -1, int extra = 0) {
    p.merged = true;
    Planner planner(kClock, kOverhead, kMinPeriod);
    planner.begin(steps, p);
    Packet packet;
    Merged r;
    double last = -double(kMinPeriod);  // output starts this much before the ideal motion
    // After Stop: ideal motion is constant speed for under one step, then braking.
    bool stopped = false;
    double stop_x = 0, stop_t = 0, stop_v = 0, cruise_end = 0;
    const double v0 = std::fmin(p.start_speed, p.speed);
    const auto ideal = [&](double x) {
        if (!stopped) return ideal_time(x, steps, p);
        if (x <= cruise_end) return stop_t + (x - stop_x) / stop_v;
        const double v = std::sqrt(std::fmax(v0 * v0, stop_v * stop_v - 2 * p.accel * (x - cruise_end)));
        return stop_t + (cruise_end - stop_x) / stop_v + (stop_v - v) / p.accel;
    };
    double before = -1;  // ideal time of the step before
    while (planner.next(packet)) {
        CHECK(packet.count >= 1 && packet.period_cycles >= kMinPeriod);
        const double length = double(packet.count) * packet.period_cycles;
        CHECK(packet.count == 1 || length <= MergedPacker::kMaxPacketSeconds * kClock + packet.period_cycles);
        const double base = last + kOverhead;
        for (uint32_t k = 1; k <= packet.count; ++k) {
            const double t = base + double(k) * packet.period_cycles;
            const double want = ideal(r.steps + 0.5) * kClock;
            // Half the gap also limits the error. Allow a few cycles of rounding.
            // The first step has no gap before it, so use the one after.
            const double gap = before >= 0 ? want - before
                             : steps > 1 ? ideal(1.5) * kClock - want : 2 * want;
            const double limit = std::fmin(p.limit_us * 150, gap / 2 * 1.02) + 4;
            if (std::fabs(t - want) > limit) {
                printf("steps %u speed %g accel %g limit %g stop %d: step %u is off by %.1f cycles, "
                       "limit %.1f\n", steps, p.speed, p.accel, p.limit_us, stop_after, r.steps,
                       t - want, limit);
                CHECK(false);
            }
            r.worst_us = std::fmax(r.worst_us, std::fabs(t - want) / 150);
            before = want;
            last = t;
            ++r.steps;
        }
        r.fastest = std::fmax(r.fastest, double(kClock) / packet.period_cycles);
        if (packet.count > r.longest_steps) r.longest_steps = packet.count;
        CHECK(r.steps == planner.planned_steps() && std::llround(last + kMinPeriod) == (long long)planner.planned_cycles());
        CHECK(planner.speed() <= p.speed * (1 + 1e-9) && planner.speed() >= v0 * (1 - 1e-6));
        if (int(++r.packets) == stop_after) {
            const auto mark = planner.mark();
            const double speed = planner.speed();
            Packet unused;
            for (int i = 0; i < extra; ++i) planner.next(unused);
            planner.rewind(mark);
            CHECK(planner.planned_steps() == r.steps && planner.speed() == speed);
            const double v = planner.speed(), t = ideal(r.steps - 0.5);
            planner.decelerate_to_stop();
            if (p.accel <= 0) {
                CHECK(planner.done());
            } else {
                const double x = r.steps - 0.5, brake = (v * v - v0 * v0) / (2 * p.accel);
                const double end = std::ceil(x + brake);
                if (end < steps) {
                    stop_x = x, stop_t = t, stop_v = v, cruise_end = end - brake;
                    stopped = true;
                    steps = uint32_t(end);
                }
            }
        }
    }
    if (planner.late_steps()) {
        printf("steps %u speed %g accel %g start %g limit %g stop %d: %u late steps\n", steps,
               p.speed, p.accel, p.start_speed, p.limit_us, stop_after, planner.late_steps());
        CHECK(false);
    }
    CHECK(planner.done());
    if (p.accel > 0 || stop_after < 0) CHECK(r.steps == steps);
    r.seconds = last / kClock;
    return r;
}

static int test_merged() {
    int cases = 0;
    double worst = 0, fastest = 0;
    for (double speed : {1.0, 50.0, 6000.0, 40000.0, 150000.0})
        for (double accel : {0.0, 1.0, 500.0, 8000.0, 200000.0, 2000000.0})
            for (double start : {1.0, 80.0, 5000.0})
                for (double limit : {1.0, 2.0, 5.0, 10.0, 25.0})
                    for (uint32_t steps : {1u, 2u, 7u, 1000u, 25600u}) {
                        MotionParams p{speed, accel, start, 2000};
                        p.limit_us = limit;
                        for (int stop : {-1, 1, 2, 5, 50, 300})
                            for (int extra : {0, 1, 8, 128}) {
                                if (stop < 0 && extra) continue;
                                const Merged r = run_merged(steps, p, stop, extra);
                                worst = std::fmax(worst, r.worst_us);
                                fastest = std::fmax(fastest, r.fastest);
                                ++cases;
                            }
                    }
    MotionParams fast{150000, 2000000, 80, 2000};
    run_merged(3000000, fast);
    run_merged(3000000, fast, 400);
    MotionParams slow{3000, 100, 1, 2000};
    run_merged(1000000, slow);
    printf("A2: %d cases, worst error %.2f us, shortest period = %.0f steps/s\n",
           cases + 3, worst, fastest);

    // Leaving A2 must give exactly the normal packing again.
    Planner used(kClock, kOverhead, kMinPeriod), fresh(kClock, kOverhead, kMinPeriod);
    MotionParams p;
    Packet a, b;
    p.merged = true;
    used.begin(1000, p);
    used.next(a);
    p.merged = false;
    used.begin(25600, p);
    fresh.begin(25600, p);
    while (fresh.next(b)) CHECK(used.next(a) && a.count == b.count && a.period_cycles == b.period_cycles);
    CHECK(!used.next(a) && used.planned_cycles() == fresh.planned_cycles());

    printf("25600 steps, 6000/s, 8000/s^2. Packets:");
    uint32_t normal = 0;
    fresh.begin(25600, p);
    while (fresh.next(b)) ++normal;
    printf(" normal 2 ms = %u", normal);
    for (double limit : {2.0, 5.0, 10.0, 25.0}) {
        p.limit_us = limit;
        const Merged r = run_merged(25600, p);
        // It ends at the last step, half a step before the ideal end of the move.
        CHECK(std::fabs(r.seconds - ideal_time(25599.5, 25600, p)) < limit * 1e-6 + 1e-7);
        printf(", A2 %g us = %u", limit, r.packets);
    }
    printf("\n");
    return cases + 4;
}

int main() {
    int cases = test_merged();
    for (double speed : {50.0, 6000.0, 40000.0, 150000.0})
        for (double accel : {0.0, 500.0, 8000.0, 200000.0, 2000000.0})
            for (uint32_t batch : {500u, 2000u, 20000u, 83000u, 100000u})
                for (uint32_t steps : {1u, 2u, 7u, 1000u, 25600u, 1000000u}) {
                    const MotionParams p{speed, accel, 80, batch};
                    run(steps, p);
                    for (int stop : {1, 5, 50}) run(steps, p, stop);
                    cases += 4;
                }

    for (uint32_t limit : {1u, 16u}) {  // benchmark limit on steps per packet
        MotionParams limited;
        limited.max_batch_steps = limit;
        limited.merged = false;  // the benchmarks limit normal packing
        Planner planner = run(25600, limited);
        CHECK(std::fabs(double(planner.planned_cycles()) / kClock - ideal_seconds(25600, limited)) < 0.002);
        planner.begin(25600, limited);
        Packet packet;
        uint32_t packets = 0;
        while (planner.next(packet)) {
            CHECK(packet.count <= limit);
            ++packets;
        }
        CHECK(packets >= 25600 / limit);
        cases += 2;
    }

    const MotionParams p;  // the original MicroPython test move
    const double actual = double(run(25600, p).planned_cycles()) / kClock;
    const double ideal = ideal_seconds(25600, p);
    printf("25600-step move: planned %.6f s, ideal %.6f s\n", actual, ideal);
    CHECK(std::fabs(actual - ideal) < 0.002);

    const MotionParams constant{6000, 0, 80, 2000};
    CHECK(std::fabs(double(run(60000, constant).planned_cycles()) / kClock - 10.0) < 1e-6);
    printf("%d cases passed\n", cases);
}
