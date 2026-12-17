// Checks the kinematics hook in motion/gcode.cpp with the wall plotter (motion/wall_plotter.*):
// lines are cut into segments, speeds follow the motors' path, rounding never adds up, points
// out of reach are refused, and cord lengths go back to the same point. No Pico.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "gcode.hpp"
#include "wall_plotter.hpp"

namespace {
int failures = 0;

void check(bool ok, const char* what) {
    if (!ok) {
        printf("FAIL %s\n", what);
        ++failures;
    }
}

struct Collect : gcode::Output {
    std::vector<gcode::Move> moves;
    void move(const gcode::Move& m) override { moves.push_back(m); }
    void pause(double) override {}
};
}  // namespace

int main() {
    // Anchors 500 mm either side of home and 400 mm above it. Cut lines into 1 mm pieces.
    const double left[2] = {-500, 400}, right[2] = {500, 400};
    const gcode::WallPlotter cords(left, right, 1);
    const double spm = 4096 / (M_PI * 20);  // a 28BYJ-48 half stepping a 20 mm spool
    gcode::Settings s;
    s.axes = 2;
    s.steps_per_mm[0] = s.steps_per_mm[1] = spm;
    s.max_speed[0] = s.max_speed[1] = 20;
    s.kinematics = &cords;
    // Start at home: motor positions are cord lengths from there, so both start at 0.
    const double cord = std::hypot(500, 400);
    s.start_steps[0] = s.start_steps[1] = 0;

    Collect out;
    gcode::Parser p(s, out);
    check(p.line("G1 X100 Y0 F600") == gcode::Status::Ok, "a straight line");
    check(out.moves.size() == 100, "cut into 1 mm pieces");
    long long l = s.start_steps[0], r = s.start_steps[1];
    for (const gcode::Move& m : out.moves) l += m.steps[0], r += m.steps[1];
    // Exactly the end's own microstep (in the maths' precision): the pieces' rounding never adds up.
    const gcode::real end[2] = {100, 0};
    gcode::real end_motors[2];
    cords.to_motors(end, end_motors, 2);
    const gcode::real k = static_cast<gcode::real>(spm);
    check(l == std::llround(std::nearbyint(end_motors[0] * k)), "the left cord ends exactly");
    check(r == std::llround(std::nearbyint(end_motors[1] * k)), "the right cord ends exactly");
    check(std::llabs(l - std::llround((std::hypot(600, 400) - cord) * spm)) <= 1, "within a microstep of exact maths");
    // 10 mm/s along the line. Here the cords together move about 1.1 mm per mm drawn, so the
    // planner's speed along the motors' path is that much faster.
    const double dl = std::hypot(501, 400) - cord, dr = std::hypot(499, 400) - cord;
    const double first = out.moves.front().speed / spm;
    // The start comes from whole microsteps, so it's up to 0.01 mm off.
    check(std::fabs(first / (10 * std::hypot(dl, dr)) - 1) < 1e-4, "speed follows the motors' path");
    check(p.line("G1 X0 Y410") == gcode::Status::Error, "a point above the anchors");
    check(!strcmp(p.message(), "this point can't be reached"), "the error says why");
    check(p.line("G1 X600 Y0") == gcode::Status::Error, "a point outside the anchors");

    // Cord lengths and back, anywhere below the anchors: within a micron (a microstep of
    // cord is 15 um), in single precision.
    double worst = 0;
    for (double x = -450; x <= 450; x += 37.5) {
        for (double y = 350; y >= -900; y -= 41.25) {
            const gcode::real xy[2] = {static_cast<gcode::real>(x), static_cast<gcode::real>(y)};
            gcode::real motors[2], back[2];
            check(cords.to_motors(xy, motors, 2), "a point below the anchors can be reached");
            cords.from_motors(motors, back, 2);
            worst = std::fmax(worst, std::hypot(back[0] - x, back[1] - y));
        }
    }
    printf("cord lengths and back: worst %.3g mm\n", worst);
    check(worst < 1e-3, "cord lengths give the same point back");
    const gcode::real home[2] = {0, 0};
    gcode::real at_home[2];
    cords.to_motors(home, at_home, 2);
    check(at_home[0] == 0 && at_home[1] == 0, "both cords are 0 at home");
    // Anchors at different heights.
    const double low[2] = {-300, 250}, high[2] = {450, 600};
    const gcode::WallPlotter tilted(low, high, 2);
    const gcode::real point[2] = {120, -80};
    gcode::real m2[2], back2[2];
    tilted.to_motors(point, m2, 2);
    tilted.from_motors(m2, back2, 2);
    check(std::hypot(back2[0] - 120, back2[1] + 80) < 1e-3, "tilted anchors give the same point back");

    // Pieces: a hair over a whole number isn't one more, and max_segments caps them.
    const gcode::real p0[2] = {0, 0}, p1[2] = {10.000001f, 0}, p2[2] = {10.5f, 0};
    check(cords.segments(p0, p1, 2) == 10 && cords.segments(p0, p2, 2) == 11, "pieces of 1 mm");
    Collect capped;
    gcode::Settings sc = s;
    sc.max_segments = 7;
    gcode::Parser pc(sc, capped);
    pc.line("G1 X100 Y-50 F600");
    check(capped.moves.size() == 7, "max_segments caps the pieces");

    // Cartesian: one piece, speed is F.
    Collect flat;
    gcode::Settings c;
    c.steps_per_mm[0] = 100;
    c.max_speed[0] = 50;
    gcode::Parser q(c, flat);
    q.line("G1 X10 F600");
    check(flat.moves.size() == 1 && flat.moves[0].steps[0] == 1000 && flat.moves[0].speed == 1000,
          "Cartesian is one move at F");
    if (failures) return 1;
    printf("kinematics tests passed\n");
    return 0;
}
