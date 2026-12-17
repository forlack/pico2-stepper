// gcode::read_number and gcode::code_name against the C library they stand in for: the same
// bits as strtod, the same text as snprintf("%c%g"), for random and edge-case G-code numbers.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>

#include "gcode.hpp"

namespace {
int failures = 0;

void check_number(const std::string& text) {
    const double fast = gcode::read_number(text.data(), text.size());
    const double slow = strtod(text.c_str(), nullptr);
    if (memcmp(&fast, &slow, sizeof fast) != 0) {
        if (++failures <= 10) printf("read_number(\"%s\") = %.17g, strtod %.17g\n", text.c_str(), fast, slow);
    }
}

void check_code(char letter, double value) {
    char fast[40], slow[40];
    gcode::code_name(letter, value, fast, sizeof fast);
    snprintf(slow, sizeof slow, "%c%g", letter, value);
    if (strcmp(fast, slow) != 0) {
        if (++failures <= 10) printf("code_name(%c, %.17g) = %s, snprintf %s\n", letter, value, fast, slow);
    }
}
}  // namespace

int main() {
    // Numbers as the parser passes them: [+-]digits[.digits] or [+-].digits.
    for (const char* t : {"0", "-0", "+0", "0.0", "-0.0", ".5", "-.5", "+.5", "5.", "-5.", "007", "0.000",
                          "00012.3400", "0.1", "0.2", "0.3", "123456789012345", "1234567890123456",
                          "9007199254740993", "999999999999999", "9999999999999999", "0.000000000000000000001",
                          "0.0000000000000000000001", "0.00000000000000000000001", "1.7976931348623157",
                          "100000000000000000000000", "4.35", "-120", "5.129", "-59.096", "600", "90"}) {
        check_number(t);
    }
    std::mt19937_64 rng(1);
    const auto pick = [&](int n) { return static_cast<int>(rng() % static_cast<uint64_t>(n)); };
    int tried = 0;
    for (; tried < 500000; ++tried) {
        std::string t;
        const int sign = pick(4);
        if (sign == 1) t += '-';
        if (sign == 2) t += '+';
        const int whole = pick(4) == 0 ? 0 : pick(21);
        const int decimals = pick(3) == 0 ? -1 : pick(26);  // -1: no point
        for (int i = 0; i < whole; ++i) t += static_cast<char>('0' + pick(10));
        if (decimals >= 0) {
            t += '.';
            for (int i = 0; i < decimals; ++i) t += static_cast<char>('0' + pick(10));
        }
        if (!whole && decimals <= 0) t += '0';  // the parser always has a digit
        if (t.back() == '.' && !whole) t += '5';
        check_number(t);
    }
    // G and M words: whole numbers, near-whole ones, fractions, -0, big ones.
    for (double v : {0.0, -0.0, 1.0, 90.0, 91.0, 999999.0, 1e6, -1e6, 1e7, 0.5, 90.0000001, 89.9999999, 1e-7, -3.0,
                     -999999.0, 123456.5, 1e21, 2.5e-300}) {
        check_code('G', v);
        check_code('M', v);
    }
    for (int i = 0; i < 200000; ++i) {
        const double whole = static_cast<double>(static_cast<int64_t>(rng() % 4000000) - 2000000);
        check_code('G', whole);
        check_code('M', whole + static_cast<double>(rng() % 1000) / 1000);
        const std::string t = std::to_string(rng() % 100000) + "." + std::to_string(rng() % 1000);
        check_code('G', strtod(t.c_str(), nullptr));
    }
    if (failures) {
        printf("number tests: %d failed\n", failures);
        return 1;
    }
    printf("number tests passed (%d numbers like strtod, 600,000 codes like %%g)\n", tried);
    return 0;
}
