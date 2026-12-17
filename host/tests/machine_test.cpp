// Checks `axes` parsing and pin rules (src/machine.cpp) on the PC.
#include <cmath>
#include <cstdio>
#include <sstream>
#include <string>
#include <vector>

#include "machine.hpp"

namespace {
int failures = 0;

// Parses a line of words. Returns the error, or "" and the formatted result in `out`.
std::string run(const std::string& line, std::string* out = nullptr) {
    std::istringstream in(line);
    std::vector<std::string> words;
    for (std::string w; in >> w;) words.push_back(w);
    std::vector<const char*> pointers;
    for (const std::string& w : words) pointers.push_back(w.c_str());
    Machine m;
    const char* error = machine::parse(pointers.data(), static_cast<int>(pointers.size()), m);
    if (error) return error;
    if (out) {
        char text[machine::kMaxFormatted];
        machine::format(m, text, sizeof text);
        *out = text;
    }
    return "";
}

void accepts(const std::string& line, const std::string& formatted = "") {
    std::string out;
    const std::string error = run(line, &out);
    const std::string want = formatted.empty() ? line : formatted;
    if (!error.empty() || out != want) {
        printf("FAIL accepts '%s': error '%s', got '%s'\n", line.c_str(), error.c_str(), out.c_str());
        ++failures;
    }
}

void rejects(const std::string& line, const char* error_part) {
    const std::string error = run(line);
    if (error.empty() || error.find(error_part) == std::string::npos) {
        printf("FAIL rejects '%s': got '%s', wanted '%s'\n", line.c_str(), error.c_str(), error_part);
        ++failures;
    }
}
}  // namespace

int main() {
    // Today's wiring, and the shortcuts' defaults.
    accepts("x a4988 3 4 !2");
    accepts("x uln2003 6 half y a4988 3 4 !2");
    accepts("x uln2003 6 full rev");
    accepts("y a4988 3 4 !2 x uln2003 6 half", "x uln2003 6 half y a4988 3 4 !2");
    accepts("x uln2003 6 half y none", "x uln2003 6 half");
    // Wall plotter: two ULN2003s, one reversed.
    accepts("x uln2003 6 half y uln2003 10 half rev");
    // Two A4988s on one EN pin, and an A4988 without EN, or with EN active high.
    accepts("x a4988 3 4 !2 y a4988 5 6 !2");
    accepts("x a4988 3 4 -");
    accepts("x a4988 3 4 2");
    {
        Machine m;
        m.axis[0] = machine::default_a4988();
        m.axis[1] = machine::default_uln2003(true);
        if (machine::check(m) != nullptr) {
            printf("FAIL defaults clash\n");
            ++failures;
        }
    }

    // A wall plotter and a pen, after max, written back in one order.
    const std::string xy = "x uln2003 6 half steps 4096 mm 62.8 y uln2003 10 half rev steps 4096 mm 62.8 ";
    accepts(xy + "max 15 30 5 wall -300 400 300 400 2 pen 14 1000 1500 250");
    accepts(xy + "pen 14 1000 1500 250 wall -300 400 300 400 2 max 15 30 5",
            xy + "max 15 30 5 wall -300 400 300 400 2 pen 14 1000 1500 250");
    accepts(xy + "max 15 30 5 wall -250.5 380 410 512.25 0.5");
    accepts("x a4988 3 4 !2 pen 14 600 2400 0");
    rejects(xy + "wall -300 400 300 400 2", "needs X and Y with steps, mm and max");
    rejects("x uln2003 6 half steps 4096 mm 62.8 max 15 30 5 wall -300 400 300 400 2", "needs X and Y");
    rejects(xy + "max 15 30 5 wall 10 400 300 400 2", "home must be below the anchors");
    rejects(xy + "max 15 30 5 wall -300 -5 300 400 2", "home must be below the anchors");
    rejects(xy + "max 15 30 5 wall -300 400 300 400 0", "segment length");
    rejects(xy + "max 15 30 5 wall -300 400 300 2", "usage: wall");
    rejects(xy + "max 15 30 5 wall -300 400 300 400 2 wall -300 400 300 400 2", "usage: wall");
    rejects(xy + "max 15 30 5 pen 14 1000 3000 250", "pulse widths");
    rejects(xy + "max 15 30 5 pen 14 1000 1500 -1", "pen wait");
    rejects(xy + "max 15 30 5 pen 7 1000 1500 250", "used twice");
    rejects(xy + "max 15 30 5 pen 14 1000", "usage: pen");
    rejects(xy + "max 15 30 5 pen 14 1000 1500 250 pen 15 1000 1500 250", "usage: pen");
    rejects(xy + "pen 14 1000 1500 250 x a4988 3 4 !2", "usage: max");
    rejects("", "x needs a driver");
    rejects("y a4988 3 4 !2", "x needs a driver");
    rejects("x none", "x needs a driver");
    rejects("x stepper 3 4 2", "driver is");
    rejects("z a4988 3 4 2", "usage");
    rejects("x a4988 3 4", "usage: a4988");
    rejects("x a4988 3 four !2", "usage: a4988");
    rejects("x a4988 3 4 !", "usage: a4988");
    rejects("x uln2003 6", "usage: uln2003");
    rejects("x uln2003 6 quarter", "usage: uln2003");
    rejects("x a4988 3 4 !2 x a4988 5 6 !7", "each axis once");
    rejects("x a4988 3 4 !2 extra", "usage");
    rejects("x a4988 3 3 !2", "used twice");
    rejects("x uln2003 6 half y a4988 9 10 !2", "used twice");
    rejects("x uln2003 6 half y uln2003 8 half", "used twice");
    rejects("x a4988 3 4 !2 y a4988 5 6 2", "used twice");   // same EN, other polarity
    rejects("x a4988 3 4 !2 y uln2003 2 half", "used twice");
    rejects("x a4988 25 4 !2", "GPIO 0-22");                  // the LED
    rejects("x a4988 3 4 !23", "GPIO 0-22");
    rejects("x uln2003 20 half", "ULN2003 pins");             // 20-23
    rejects("x uln2003 26 half", "ULN2003 pins");             // 26-29: 29 is in use
    rejects("x a4988 48 4 !2", "usage: a4988");

    // ULN2003 pins as a list: the Pico needs them in a row, a timer board doesn't.
    accepts("x uln2003 6,7,8,9 half", "x uln2003 6 half");
    rejects("x uln2003 6,8,7,9 half", "four in a row");
    rejects("x uln2003 6,7,8 half", "usage: uln2003");
    machine::set_board({[](int pin) { return pin >= 4 && pin <= 33; }, false, "pins must be GPIO 4-33"});
    accepts("x uln2003 25,26,27,14 half y a4988 32 33 -");
    rejects("x uln2003 25,26,27,25 half", "used twice");
    rejects("x a4988 3 4 -", "pins must be GPIO 4-33");
    machine::set_board({machine::pico_usable, true, "pins must be GPIO 0-22 or 26-28"});

    // Motion numbers for G-code on the board, and [printer]'s limits.
    accepts("x uln2003 6 half rev steps 4096 mm 30 vel 10 y a4988 3 4 !2 steps 16384 mm 31.41592654 acc 20 max 10 20 5");
    accepts("x a4988 3 4 !2 mm 40 steps 800", "x a4988 3 4 !2 steps 800 mm 40");
    accepts("x a4988 3 4 !2 steps 800 mm 0.1 max 450 600 0.5");
    rejects("x a4988 3 4 !2 steps 800", "steps and mm go together");
    rejects("x a4988 3 4 !2 steps 0 mm 30", "above 0");
    rejects("x a4988 3 4 !2 steps 800 mm 30 max 450 600", "usage: max");
    rejects("x a4988 3 4 !2 steps 800 mm 30 max 450 600 5 y a4988 5 6 7", "usage: max");
    rejects("x a4988 3 4 !2 max 450 600 5", "max needs steps and mm");
    {
        const char* w[] = {"x", "a4988", "3", "4", "!2", "steps", "800", "mm", "40", "vel", "50", "acc", "100",
                           "y", "uln2003", "6", "half", "steps", "4096", "mm", "30", "acc", "50",
                           "max", "300", "3000", "5"};
        Machine m;
        if (machine::parse(w, 27, m) || !m.has_motion() || m.axis_velocity(0) != 50 ||
            m.axis_velocity(1) != 300 || m.accel() != 50 || m.axis[0].steps_per_mm() != 20) {
            printf("FAIL motion numbers\n");
            ++failures;
        }
        // Caps for `move` and `j`: X at most 50 mm/s = 1,000 X microsteps/s; Y (4096/30 per mm)
        // at most 300 mm/s; the path at most 300 mm/s. Weight: X microsteps per Y microstep.
        const double ky = 4096 / 30.0, weight = 20 / ky;
        const auto near = [](double a, double b) { return std::fabs(a - b) < 1e-6 * b; };
        const bool ok = near(m.cap_speed(100, 0, 5000), 1000) && m.cap_speed(100, 0, 800) == 800 &&
                        near(m.cap_speed(0, 100, 1e9, weight), 300 * 20) &&       // the path, in X units
                        near(m.cap_speed(0, 100, 1e9, 1), 300 * ky) &&       // weight 1: Y's own units
                        near(m.cap_speed(100, 100 / weight, 1e9, weight), 1000 * std::sqrt(2.0)) &&  // X limits a diagonal
                        near(m.cap_accel(1e9), 50 * 20) && near(m.cap_accel(1e9, weight), 50 * 20) &&
                        near(m.cap_accel(1e9, 1), 50 * 20);
        Machine bare;
        bare.axis[0] = machine::default_a4988();
        if (!ok || bare.cap_speed(100, 0, 5000) != 5000 || bare.cap_accel(7) != 7) {
            printf("FAIL caps for move and j\n");
            ++failures;
        }
    }

    if (failures) {
        printf("machine_test: %d failed\n", failures);
        return 1;
    }
    printf("machine_test: all passed\n");
    return 0;
}
