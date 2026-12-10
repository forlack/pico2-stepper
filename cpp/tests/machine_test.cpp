// Checks `axes` parsing and pin rules (src/machine.cpp) on the PC.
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
        char text[96];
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

    if (failures) {
        printf("machine_test: %d failed\n", failures);
        return 1;
    }
    printf("machine_test: all passed\n");
    return 0;
}
