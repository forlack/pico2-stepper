#pragma once
// Which driver each axis uses, and on which pins. The PC keeps this in a Klipper-style
// config file and sends it with `axes` (see cpp/README.md). Plain C++, so the PC tests
// can check parsing and pin rules.
//
//   axes x a4988 STEP DIR EN [rev] [y ...]   EN: pin, !pin (active low) or - (none)
//   axes x uln2003 IN1 half|full [rev] [y ...]   IN1-IN4 on IN1 .. IN1+3
//   y none, or no y: one motor
#include <cstddef>
#include <cstdint>

enum class AxisType : uint8_t { None, A4988, Uln2003 };

struct AxisConfig {
    AxisType type = AxisType::None;
    int step = -1, dir = -1;   // A4988
    int enable = -1;           // A4988, optional
    bool enable_low = true;    // the A4988's EN is on when low
    int coil = -1;             // ULN2003: IN1. IN2-IN4 follow it
    bool half = true;          // ULN2003: half or full step
    bool rev = false;          // reverse the direction
};

struct Machine {
    AxisConfig axis[2];  // X, Y
    bool xy() const { return axis[1].type != AxisType::None; }
};

namespace machine {
// The wiring each driver had before config files: A4988 on GP2-GP4, ULN2003 on GP6-GP9.
AxisConfig default_a4988();
AxisConfig default_uln2003(bool half);

// GPIO pins this board can use: 0-22 and 26-28 (23-25 and 29 are used on the Pico 2).
bool usable(int pin);
// Parses the words after "axes". nullptr on success, or an error.
const char* parse(const char* const* words, int count, Machine& out);
// Pins must be usable and not shared, except one EN for two A4988s.
const char* check(const Machine& m);
// The same words parse() takes, e.g. "x uln2003 6 half y a4988 3 4 !2".
void format(const Machine& m, char* out, size_t size);
// An axis's pins, for checks. Returns how many.
int pins(const AxisConfig& a, int out[6]);
}  // namespace machine
