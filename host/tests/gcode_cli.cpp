// Runs motion/gcode.cpp on a G-code file for tests/gcode_cross_test.py, which compares it
// with gcode.py. Usage: gcode_cli SPM MAX_SPEED START X_ONLY PATH [Y_SPM Y_MAX Y_START] [options] < file
// PATH: the most along the path in mm/s, 0 for none. Options: --pen, --pen-down,
// --segments N (the most pieces a line is cut into), --wall LX LY RX RY SEGMENT.
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "gcode.hpp"
#include "wall_plotter.hpp"

namespace {
struct Job {
    std::vector<gcode::Move> moves;
    std::vector<int> lines;
    double pause = 0;
    const char* pen = "-";
};

struct Collect : gcode::Output {
    std::vector<Job> jobs{1};
    int line = 0;
    std::vector<int> slowed;
    void move(const gcode::Move& m) override {
        jobs.back().moves.push_back(m);
        if (m.slowed) slowed.push_back(line);
    }
    void pause(double seconds) override {
        jobs.back().pause = seconds;
        jobs.emplace_back();
    }
    void pen(bool down) override {
        jobs.back().pen = down ? "down" : "up";
        jobs.emplace_back();
    }
};
}  // namespace

int main(int argc, char** argv) {
    int positional = 1;
    while (positional < argc && std::string(argv[positional]).rfind("--", 0) != 0) ++positional;
    if (positional != 6 && positional != 9) return 2;
    gcode::Settings s;
    s.axes = positional == 9 ? 2 : 1;
    gcode::WallPlotter wall;
    for (int i = positional; i < argc; ++i) {
        const std::string option = argv[i];
        if (option == "--pen") {
            s.pen = true;
        } else if (option == "--pen-down") {
            s.pen_down = true;
        } else if (option == "--segments" && i + 1 < argc) {
            s.max_segments = atoi(argv[++i]);
        } else if (option == "--wall" && i + 5 < argc) {
            const double left[2] = {atof(argv[i + 1]), atof(argv[i + 2])};
            const double right[2] = {atof(argv[i + 3]), atof(argv[i + 4])};
            wall = gcode::WallPlotter(left, right, atof(argv[i + 5]));
            s.kinematics = &wall;
            i += 5;
        } else {
            return 2;
        }
    }
    s.path_speed = atof(argv[5]);
    s.steps_per_mm[0] = atof(argv[1]);
    s.max_speed[0] = atof(argv[2]);
    s.start_steps[0] = atoll(argv[3]);
    s.x_only = atoi(argv[4]);
    if (s.axes == 2) {
        s.steps_per_mm[1] = atof(argv[6]);
        s.max_speed[1] = atof(argv[7]);
        s.start_steps[1] = atoll(argv[8]);
    }
    std::string text;
    char buffer[65536];
    for (size_t n; (n = fread(buffer, 1, sizeof buffer, stdin)) > 0;) text.append(buffer, n);

    Collect out;
    gcode::Parser parser(s, out);
    int errors = 0;
    size_t at = 0;
    while (at < text.size() && errors < 20) {
        size_t end = text.find_first_of("\r\n", at);
        if (end == std::string::npos) end = text.size();
        const std::string line = text.substr(at, end - at);
        at = end + (text.compare(end, 2, "\r\n") == 0 ? 2 : 1);
        ++out.line;
        const gcode::Status status = parser.line(line.c_str());
        if (status == gcode::Status::Error) {
            printf("error %d %s\n", out.line, parser.message());
            ++errors;
        }
        if (status == gcode::Status::End) break;
    }
    if (out.jobs.back().moves.empty()) out.jobs.pop_back();
    for (const Job& job : out.jobs) {
        printf("job %.17g %s\n", job.pause, job.pen);
        for (const gcode::Move& m : job.moves) {
            if (s.axes == 2) printf("move %d %d %.17g\n", m.steps[0], m.steps[1], m.speed);
            else printf("move %d %.17g\n", m.steps[0], m.speed);
        }
    }
    for (int line : out.slowed) printf("slowed %d\n", line);
    printf("summary %d %d %.17g %.17g\n", parser.skipped(), parser.too_short(), parser.end_mm(0),
           s.axes == 2 ? parser.end_mm(1) : 0.0);
}
