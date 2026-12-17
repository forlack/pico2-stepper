#pragma once
// Which driver each axis uses, and on which pins. The PC keeps this in a Klipper-style
// config file and sends it with `axes` (see boards/pico/README.md). Plain C++, so the PC tests
// can check parsing and pin rules.
//
//   axes x a4988 STEP DIR EN [rev] [MOTION] [y ...] [max VEL ACCEL CORNER]
//   axes x uln2003 IN1 half|full [rev] [MOTION] [y ...] [max ...]   IN1-IN4 on IN1 .. IN1+3
//   axes x uln2003 P1,P2,P3,P4 half|full ...   IN1-IN4 on any four pins (not on the Pico)
//   EN: pin, !pin (active low) or - (none). y none, or no y: one motor
//   MOTION, for G-code on the board: steps N (microsteps per turn), mm R (rotation_distance),
//   and optionally vel V (mm/s) and acc A (mm/s²), the axis's own limits.
//   max: the config's [printer] max_velocity, max_accel and square_corner_velocity.
//   After max, in any order (written in this one):
//   wall LX LY RX RY SEG: kinematics: wallplotter. Anchors from home (mm), piece length (mm)
//   pen PIN UP DOWN WAIT: a pen servo. Pulse widths up and down (us), WAIT ms to move
#include <cstddef>
#include <cstdint>

enum class AxisType : uint8_t { None, A4988, Uln2003 };

struct AxisConfig {
    AxisType type = AxisType::None;
    int step = -1, dir = -1;   // A4988
    int enable = -1;           // A4988, optional
    bool enable_low = true;    // the A4988's EN is on when low
    int coil = -1;             // ULN2003: IN1
    int coils[4] = {-1, -1, -1, -1};  // ULN2003: IN1-IN4. On the Pico, coil .. coil+3
    bool half = true;          // ULN2003: half or full step
    bool rev = false;          // reverse the direction
    // For G-code on the board. 0: not given.
    double steps_per_turn = 0, rotation_distance = 0, max_velocity = 0, max_accel = 0;
    double steps_per_mm() const { return rotation_distance > 0 ? steps_per_turn / rotation_distance : 0; }
};

struct WallConfig {  // [wallplotter] (wall_plotter.hpp)
    bool on = false;
    double left[2] = {0, 0}, right[2] = {0, 0};  // anchors, mm from home
    double segment = 2;                            // mm
};

struct PenConfig {  // [pen]: a hobby servo
    int pin = -1;  // -1: no pen
    double up_us = 0, down_us = 0;  // pulse widths
    double wait_ms = 0;             // how long it takes to move
};

struct Machine {
    AxisConfig axis[2];  // X, Y
    double max_velocity = 0, max_accel = 0, corner = 5;  // [printer]. 0: not given
    WallConfig wall;
    PenConfig pen;
    bool xy() const { return axis[1].type != AxisType::None; }
    // Everything G-code on the board needs: steps and mm for each axis, and the limits.
    bool has_motion() const;
    double axis_velocity(int axis) const;  // mm/s: its own, never over the printer's
    double accel() const;                  // mm/s² along the path: the smallest given
    // A safety net for moves that don't come from G-code (`move`, `j`): the most a joined
    // move (dx, dy microsteps) may go, so no axis goes over its own max_velocity and the
    // path stays under max_velocity. Speeds are along the path in weighted microsteps, one
    // Y microstep counting as y_weight. Unchanged without motion numbers.
    double cap_speed(double dx, double dy, double speed, double y_weight = 1) const;
    // The most acceleration along the path in those units, in any direction.
    double cap_accel(double accel, double y_weight = 1) const;
};

namespace machine {
// Which pins a board can use, and whether a ULN2003's four pins must be in a row (PIO
// needs that). The Pico's rules unless a board sets its own at startup.
struct BoardRules {
    bool (*usable)(int pin);
    bool coils_in_a_row;
    const char* pin_error;  // what usable() allows, for messages
};
void set_board(const BoardRules& rules);
const BoardRules& board();

// The wiring each driver had before config files: A4988 on GP2-GP4, ULN2003 on GP6-GP9.
AxisConfig default_a4988();
AxisConfig default_uln2003(bool half);

// GPIO pins the board can use. The Pico 2: 0-22 and 26-28 (23-25 and 29 are used).
bool usable(int pin);
bool pico_usable(int pin);
// Parses the words after "axes". nullptr on success, or an error.
const char* parse(const char* const* words, int count, Machine& out);
// Pins must be usable and not shared, except one EN for two A4988s.
const char* check(const Machine& m);
// The same words parse() takes, e.g. "x uln2003 6 half y a4988 3 4 !2". Numbers use
// %.10g, as machine.py writes them, so the dashboard can compare.
void format(const Machine& m, char* out, size_t size);
constexpr int kMaxWords = 48;
constexpr size_t kMaxFormatted = 247;  // "cfg save " and the words fit a 255 character line
// The pulse widths a pen servo may use, us.
constexpr double kMinPulseUs = 400, kMaxPulseUs = 2600;
// An axis's pins, for checks. Returns how many.
int pins(const AxisConfig& a, int out[6]);
}  // namespace machine
