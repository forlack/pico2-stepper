#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>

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
static Planner run(uint32_t steps, const MotionParams& p, int stop_after = -1) {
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

int main() {
    int cases = 0;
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
