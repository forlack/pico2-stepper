#pragma once
// G-code for X, or X and Y, one line at a time: the C++ port of host/gcode.py, so a board can
// run G-code without a PC. Plain C++ with no heap, for the Pico, the ESP32 and PC tests.
// tests/gcode_cross_test.py checks it gives the same moves and errors as gcode.py.
//
//   G0 / G1 X.. Y.. F..  move. F is mm/min and stays set. Before any F, G0 uses the max
//                        speed, and G1 is an error
//   G90 / G91            absolute (the default) or relative positions
//   G92 X.. Y..          call the current position X (and Y). G10 L20 X.. does the same
//   G4 P.. or S..        pause for P milliseconds or S seconds
//   G21                  millimetres, the default and the only choice
//   M2 / M30             end of the program
//
// With a pen (Settings::pen), Z and M3/M4/M5 lift and lower it: Z above 0 is up, Z 0 or
// below is down (G91 adds to it, G92 Z renames it); M3 and M4 lower it (M3 S0 lifts it) and
// M5 lifts it. A change ends the joined moves (Output::pen), before the line's move.
//
// Anything else is an error. With x_only, other axes, M codes and $ commands are skipped.
// Moves come out as whole microsteps per motor and a speed along the path in X microsteps
// (one Y microstep counts as X microsteps per mm / Y microsteps per mm), as the joined-move
// planner takes them. Rounding never adds up: positions are kept in exact mm.
#include <cstddef>
#include <cstdint>

#include "kinematics.hpp"

namespace gcode {
struct Limits {  // the board's
    double max_speed = 150000;        // microsteps/s, one axis
    double max_path_speed = 1000000;  // X/Y: weighted microsteps/s along the path
    int64_t max_steps = 16000000;     // in one move, one axis
    int64_t max_xy_steps = 8000000;   // X/Y: in one move, each axis
};

struct Settings {
    int axes = 1;                                 // 1: X, 2: X and Y
    double steps_per_mm[kMaxAxes] = {1, 1};       // microsteps per motor mm
    double max_speed[kMaxAxes] = {1, 1};          // motor mm/s
    double path_speed = 0;                        // the most along the path, mm/s. 0: none
    int64_t start_steps[kMaxAxes] = {0, 0};       // where the motors are now
    bool x_only = false;
    Limits limits;
    const Kinematics* kinematics = nullptr;       // nullptr: Cartesian
    int max_segments = 0;                         // most pieces a line is cut into. 0: no limit
    bool pen = false;                             // Z and M3/M4/M5 move a pen
    bool pen_down = false;                        // where the pen is now
};

struct Move {
    int32_t steps[kMaxAxes];
    real speed;    // microsteps/s along the path, X microsteps
    bool slowed;   // F asked for more than the axes' max speeds
};

class Output {
public:
    virtual ~Output() = default;
    virtual void move(const Move& move) = 0;
    virtual void pause(double seconds) = 0;  // ends a group of joined moves
    virtual void pen(bool down) { (void)down; }  // ends them too: lift or lower the pen
};

enum class Status { Ok, Error, End };

// What strtod gives for a G-code number ([+-]digits[.digits] or [+-].digits), and what
// snprintf("%c%g") gives for a G or M word: the same bits, but quick in the usual cases.
// The ESP32's C library does both with slow big-number arithmetic (about 300 us a line).
// host/tests/number_test.cpp checks them against the library.
double read_number(const char* text, size_t length);
void code_name(char letter, double value, char* out, size_t size);

class Parser {
public:
    static constexpr int kMaxLine = 255;
    static constexpr int kMaxWords = 32;

    Parser(const Settings& settings, Output& out);
    // One line. Error leaves the state as it was, except as gcode.py does (F still counts).
    Status line(const char* text);
    // Direct binary entry points (no ASCII parsing): run the exact same kinematics & move math.
    Status move_xy(bool rapid, double x, double y, bool has_feed, double feed_mm_min);
    void command_pen(bool down);
    Status command_pause(double seconds);
    void set_origin(double x, double y);
    const char* message() const { return message_; }  // after Error
    int skipped() const { return skipped_; }             // x_only: lines with something left out
    int too_short() const { return too_short_; }         // moves under a microstep
    double end_mm(int axis) const;                       // where the motor's plan ends
    const int64_t* planned() const { return planned_; }  // whole microsteps sent so far
    // The motors are somewhere else now (a jog, or a Stop): carry on from there, keeping
    // the modes (G90/G91, F, G92).
    void set_position(const int64_t steps[], bool pen_down);
    // For reports, as Grbl's $G and status give them.
    bool pen_down() const { return pen_down_; }
    real feed() const { return feed_; }          // mm/s, or below 0 before any F
    bool relative() const { return relative_; }
    int motion() const { return motion_; }       // 0, 1, or -1 before any
    double offset(int axis) const { return offset_[axis]; }  // G92: position - program value
    double position(int axis) const { return position_[axis]; }  // Cartesian mm, planned

private:
    Status fail(const char* format, ...);
    Status move(const double values[], const bool has[]);
    void set_pen(bool down);

    Settings s_;
    Output& out_;
    const Kinematics* kin_;
    char axes_[3];    // "X" or "XY"
    char others_[12]; // other axes, for x_only
    // The settings as the maths uses them (real): microsteps per mm, each axis's top speed in
    // mm/s, X's in microsteps/s, and the board's limits.
    real spm_[kMaxAxes];
    real tops_[kMaxAxes];
    real top_, path_speed_, max_path_speed_;
    bool relative_ = false;
    int motion_ = -1;     // 0, 1, or none yet
    real feed_ = -1;      // mm/s, or none yet
    // Cartesian mm. Double: G91 adds every move to it, and float would drift (300,000 moves
    // of 0.0001 mm end 0.1 mm short). Only the per-piece maths is real.
    double position_[kMaxAxes];
    int64_t planned_[kMaxAxes];
    double offset_[kMaxAxes] = {0, 0};
    int skipped_ = 0, too_short_ = 0;
    bool pen_down_;
    double z_ = 0;  // the pen's Z, as the program calls it

    char message_[128] = {};
};
}  // namespace gcode
