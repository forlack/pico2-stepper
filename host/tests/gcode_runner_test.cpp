// Checks motion/gcode_runner.cpp with a simulated joined-move planner: moves arrive in
// order and in batches that fit, pauses and pen changes end the joined moves and wait, busy
// works, a wall plotter's long lines fit, and errors are reported. No Pico.
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "gcode_runner.hpp"

namespace {
int failures = 0;

void check(bool ok, const char* what) {
    if (!ok) {
        printf("FAIL %s\n", what);
        ++failures;
    }
}

// Joined moves run one per tick. Time moves 1 ms a tick.
struct FakeOutput : JoinedOutput {
    std::vector<std::string> log;
    std::vector<gcode::Move> waiting;
    int64_t pos[2] = {0, 0};
    uint64_t now = 0;
    bool joined = false, ended = false;
    double accel = 0, corner = 0, weight = 0;

    const char* begin(double a, double c, double w) override {
        if (joined) return "already joined";
        if (pen_at >= 0 && now - pen_at < 20000) early = true;
        joined = true, ended = false, accel = a, corner = c, weight = w;
        log.push_back("begin");
        return nullptr;
    }
    const char* add(const gcode::Move* m, uint32_t count) override {
        if (!joined || ended || count > max_batch() || count > free_moves()) return "bad add";
        for (uint32_t i = 0; i < count; ++i) waiting.push_back(m[i]);
        log.push_back("add " + std::to_string(count));
        return nullptr;
    }
    const char* end() override {
        if (!joined) return "not joined";
        ended = true;
        log.push_back("end");
        return nullptr;
    }
    uint32_t free_moves() override { return 20 - static_cast<uint32_t>(waiting.size()); }
    uint32_t max_batch() override { return 8; }
    bool moving() override { return joined; }
    int64_t position(int axis) override { return pos[axis]; }
    uint64_t now_us() override { return now; }
    bool down = false, early = false;
    int64_t pen_at = -1;
    const char* pen(bool d, double& wait) override {
        if (joined) return "the pen moved while the motors ran";
        down = d;
        wait = 0.02;
        pen_at = static_cast<int64_t>(now);
        log.push_back(d ? "pen down" : "pen up");
        return nullptr;
    }
    bool pen_down() override { return down; }
    void tick() {
        now += 1000;
        if (!waiting.empty()) {
            pos[0] += waiting.front().steps[0];
            pos[1] += waiting.front().steps[1];
            waiting.erase(waiting.begin());
        } else if (ended && joined) {
            joined = false;
            log.push_back("stopped");
        }
    }
};

Machine xy_machine() {
    Machine m;
    m.axis[0].type = m.axis[1].type = AxisType::Uln2003;
    m.axis[0].coil = 6, m.axis[1].coil = 10;
    for (AxisConfig& a : m.axis) a.steps_per_turn = 4096, a.rotation_distance = 30;
    m.max_velocity = 10, m.max_accel = 20, m.corner = 5;
    return m;
}
}  // namespace

int main() {
    FakeOutput out;
    GcodeRunner runner;
    Machine m = xy_machine();
    check(runner.line("G0 X1") != nullptr, "a line before begin is refused");
    check(!runner.begin(m, {}, out), "begin");
    const double spm = 4096 / 30.0;
    check(out.log.empty(), "nothing starts before a move");

    // 30 moves of 1 mm, a 50 ms pause, then back to 0.
    for (int i = 1; i <= 30; ++i) {
        const std::string line = "G1 X" + std::to_string(i) + " F600";
        check(!runner.line(line.c_str()), "a move line");
    }
    check(!runner.line("G4 P50"), "a pause");
    check(!runner.line("G0 X0 Y0"), "back");
    check(runner.line("G28") && !strcmp(runner.line("G28"), "G28 needs a home switch, and there isn't one"),
          "the parser's errors come back");
    runner.end();
    check(runner.line("G0 X1") != nullptr, "no lines after end");
    for (int t = 0; t < 1000 && runner.active(); ++t) {
        runner.poll();
        out.tick();
    }
    check(runner.state() == GcodeRunner::State::Done && runner.take_finished(), "the program finishes");
    check(!runner.take_finished(), "finished is reported once");
    check(out.pos[0] == 0 && out.pos[1] == 0, "back at 0");
    check(out.accel == 20 * spm && out.corner == 5 * spm && out.weight == 1, "accel, corner and weight");
    // begin, batches of at most 8 that fit, end and stop before the pause, begin again.
    std::string all;
    for (const std::string& s : out.log) all += s + ",";
    check(all.rfind("begin,add 8,add 8,add 4,", 0) == 0, "batches of 8 while there's room");
    const size_t pause = all.find("end,stopped,begin,add 1,end,stopped,");
    check(pause != std::string::npos, "a pause ends the joined moves, then they begin again");

    // Busy: the queue only takes a line while there's room for a long one.
    FakeOutput slow;
    GcodeRunner busy;
    check(!busy.begin(m, {}, slow), "begin again");
    int taken = 0;
    while (!busy.line("G91 G0 X0.1")) ++taken;
    check(taken == static_cast<int>(GcodeRunner::kQueue - GcodeRunner::kLineRoom + 1), "busy when nearly full");
    check(!strcmp(busy.line("G0 X1"), "busy"), "it says busy");
    busy.cancel();
    check(busy.state() == GcodeRunner::State::Failed && busy.take_finished(), "cancel ends it");

    // A pen: each change ends the joined moves, waits for them to stop, moves the pen, waits
    // 20 ms, then the next moves begin. Repeats don't move it.
    Machine penned = xy_machine();
    penned.pen.pin = 13, penned.pen.up_us = 1000, penned.pen.down_us = 1500, penned.pen.wait_ms = 20;
    FakeOutput drawn;
    GcodeRunner pen;
    check(!pen.begin(penned, {}, drawn), "begin with a pen");
    for (const char* line : {"G0 X1 Z5", "G1 Z-1 F600", "G1 X2", "G1 X3", "M5", "G0 X0", "M3 S1000", "G1 Z-2 X1"}) {
        check(!pen.line(line), line);
    }
    pen.end();
    for (int t = 0; t < 1000 && pen.active(); ++t) {
        pen.poll();
        drawn.tick();
    }
    std::string steps;
    for (const std::string& s : drawn.log) steps += s + ",";
    check(pen.state() == GcodeRunner::State::Done, "the pen program finishes");
    check(steps == "begin,add 1,end,stopped,pen down,begin,add 2,end,stopped,pen up,begin,add 1,end,stopped,"
                   "pen down,begin,add 1,end,stopped,",
          "pen changes stop the motors first, and repeats do nothing");
    check(!drawn.early, "moves wait 20 ms for the pen");
    check(drawn.down, "the pen ends down");
    // Without a pen in the config, Z is an error.
    GcodeRunner flat;
    check(!flat.begin(m, {}, out), "begin without a pen");
    check(flat.line("G0 Z5") != nullptr, "Z needs a pen");
    flat.cancel();

    // A wall plotter: a long line is cut into at most kMaxSegments pieces, so it fits.
    Machine wall = xy_machine();
    wall.wall.on = true;
    wall.wall.left[0] = -400, wall.wall.left[1] = 500, wall.wall.right[0] = 400, wall.wall.right[1] = 500;
    wall.wall.segment = 1;
    FakeOutput cords;
    GcodeRunner plot;
    check(!plot.begin(wall, {}, cords), "begin a wall plotter");
    check(plot.begin(wall, {}, cords) != nullptr, "not twice");
    plot.cancel();
    check(!plot.begin(wall, {}, cords), "begin again");
    check(!plot.line("G1 X300 Y-300 F600"), "a 424 mm line");
    check(plot.room() == GcodeRunner::kQueue - GcodeRunner::kMaxSegments, "cut into kMaxSegments pieces");
    check(plot.line("G1 X300 Y500 F600") != nullptr, "above the anchors is refused");
    plot.cancel();
    GcodeRunner xonly;
    check(xonly.begin(wall, {}, cords, true) != nullptr, "X only can't be a wall plotter");

    // A config without motion numbers can't run G-code.
    Machine bare = xy_machine();
    bare.max_velocity = 0;
    GcodeRunner none;
    check(none.begin(bare, {}, out) != nullptr, "needs the motion numbers");

    if (failures) return 1;
    printf("G-code runner tests passed\n");
    return 0;
}
