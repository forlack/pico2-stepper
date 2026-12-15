// Checks the kinematics hook in motion/gcode.cpp with a non-linear example: lines are cut
// into segments, speeds follow the motors' path, and rounding never adds up. No Pico.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#include "gcode.hpp"

namespace {
int failures = 0;

void check(bool ok, const char* what) {
    if (!ok) {
        printf("FAIL %s\n", what);
        ++failures;
    }
}

// Two cords from anchors at (-500, 0) and (500, 0), like a hanging plotter (y below is
// negative). Cuts lines into 1 mm pieces.
struct Cords : gcode::Kinematics {
    bool linear() const override { return false; }
    int segments(const double from[], const double to[], int) const override {
        // A hair over a whole mm isn't one more piece.
        return static_cast<int>(std::ceil(std::hypot(to[0] - from[0], to[1] - from[1]) - 1e-6));
    }
    bool to_motors(const double xy[], double motors[], int) const override {
        if (xy[1] >= 0) return false;  // above the anchors
        motors[0] = std::hypot(xy[0] + 500, xy[1]);
        motors[1] = std::hypot(xy[0] - 500, xy[1]);
        return true;
    }
    void from_motors(const double m[], double xy[], int) const override {
        xy[0] = (m[0] * m[0] - m[1] * m[1]) / 2000;
        xy[1] = -std::sqrt(std::fmax(0, m[0] * m[0] - (xy[0] + 500) * (xy[0] + 500)));
    }
};

struct Collect : gcode::Output {
    std::vector<gcode::Move> moves;
    void move(const gcode::Move& m) override { moves.push_back(m); }
    void pause(double) override {}
};
}  // namespace

int main() {
    const Cords cords;
    const double spm = 4096 / (M_PI * 20);  // a 28BYJ-48 half stepping a 20 mm spool
    gcode::Settings s;
    s.axes = 2;
    s.steps_per_mm[0] = s.steps_per_mm[1] = spm;
    s.max_speed[0] = s.max_speed[1] = 20;
    s.kinematics = &cords;
    // Start at (0, -400): both cords sqrt(500^2 + 400^2).
    const double cord = std::hypot(500, 400);
    s.start_steps[0] = s.start_steps[1] = std::llround(cord * spm);

    Collect out;
    gcode::Parser p(s, out);
    check(p.line("G1 X100 Y-400 F600") == gcode::Status::Ok, "a straight line");
    check(out.moves.size() == 100, "cut into 1 mm pieces");
    long long left = s.start_steps[0], right = s.start_steps[1];
    for (const gcode::Move& m : out.moves) left += m.steps[0], right += m.steps[1];
    check(left == std::llround(std::hypot(600, 400) * spm), "the left cord ends exactly");
    check(right == std::llround(std::hypot(400, 400) * spm), "the right cord ends exactly");
    // 10 mm/s along the line. Here the cords together move about 1.1 mm per mm drawn, so the
    // planner's speed along the motors' path is that much faster.
    const double dl = std::hypot(501, 400) - cord, dr = std::hypot(499, 400) - cord;
    const double first = out.moves.front().speed / spm;
    // The start comes from whole microsteps, so it's up to 0.01 mm off.
    check(std::fabs(first / (10 * std::hypot(dl, dr)) - 1) < 1e-5, "speed follows the motors' path");
    check(p.line("G1 X0 Y10") == gcode::Status::Error, "a point above the anchors");
    check(!strcmp(p.message(), "this point can't be reached"), "the error says why");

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
