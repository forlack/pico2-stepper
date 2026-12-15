#pragma once
// G-code for X, or X and Y, one line at a time: the C++ port of cpp/gcode.py, so a board can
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
// Anything else is an error. With x_only, other axes, M codes and $ commands are skipped.
// Moves come out as whole microsteps per motor and a speed along the path in X microsteps
// (one Y microstep counts as X microsteps per mm / Y microsteps per mm), as the joined-move
// planner takes them. Rounding never adds up: positions are kept in exact mm.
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
};

struct Move {
    int32_t steps[kMaxAxes];
    double speed;  // microsteps/s along the path, X microsteps
    bool slowed;   // F asked for more than the axes' max speeds
};

class Output {
public:
    virtual ~Output() = default;
    virtual void move(const Move& move) = 0;
    virtual void pause(double seconds) = 0;  // ends a group of joined moves
};

enum class Status { Ok, Error, End };

class Parser {
public:
    static constexpr int kMaxLine = 255;
    static constexpr int kMaxWords = 32;

    Parser(const Settings& settings, Output& out);
    // One line. Error leaves the state as it was, except as gcode.py does (F still counts).
    Status line(const char* text);
    const char* message() const { return message_; }  // after Error
    int skipped() const { return skipped_; }             // x_only: lines with something left out
    int too_short() const { return too_short_; }         // moves under a microstep
    double end_mm(int axis) const;                       // where the motor's plan ends
    const int64_t* planned() const { return planned_; }  // whole microsteps sent so far

private:
    Status fail(const char* format, ...);
    Status move(const double values[], const bool has[]);

    Settings s_;
    Output& out_;
    const Kinematics* kin_;
    char axes_[3];    // "X" or "XY"
    char others_[12]; // other axes, for x_only
    double tops_[kMaxAxes];
    double top_;
    bool relative_ = false;
    int motion_ = -1;     // 0, 1, or none yet
    double feed_ = -1;    // mm/s, or none yet
    double position_[kMaxAxes];  // Cartesian mm
    int64_t planned_[kMaxAxes];
    double offset_[kMaxAxes] = {0, 0};
    int skipped_ = 0, too_short_ = 0;
    char message_[128] = {};
};
}  // namespace gcode
