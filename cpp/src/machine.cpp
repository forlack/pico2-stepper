#include "machine.hpp"

#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace machine {
namespace {
bool parse_pin(const char* text, int& out) {
    if (!text || !*text) return false;
    char* end;
    const long v = strtol(text, &end, 10);
    if (*end || v < 0 || v > 47) return false;
    out = static_cast<int>(v);
    return true;
}

// Reads one axis from words[i], moving i past it.
const char* parse_axis(const char* const* words, int count, int& i, AxisConfig& a) {
    const auto word = [&](int k) { return i + k < count ? words[i + k] : nullptr; };
    const char* type = word(0);
    a = AxisConfig{};
    if (type && !strcmp(type, "none")) {
        i += 1;
        return nullptr;
    }
    if (type && !strcmp(type, "a4988")) {
        a.type = AxisType::A4988;
        const char* en = word(3);
        if (!parse_pin(word(1), a.step) || !parse_pin(word(2), a.dir) || !en) {
            return "usage: a4988 STEP DIR EN|!EN|- [rev]";
        }
        if (strcmp(en, "-")) {
            a.enable_low = en[0] == '!';
            if (!parse_pin(en + (a.enable_low ? 1 : 0), a.enable)) {
                return "usage: a4988 STEP DIR EN|!EN|- [rev]";
            }
        }
        i += 4;
    } else if (type && !strcmp(type, "uln2003")) {
        a.type = AxisType::Uln2003;
        const char* mode = word(2);
        if (!parse_pin(word(1), a.coil) || !mode || (strcmp(mode, "half") && strcmp(mode, "full"))) {
            return "usage: uln2003 IN1 half|full [rev]";
        }
        a.half = !strcmp(mode, "half");
        i += 3;
    } else {
        return "driver is a4988, uln2003 or none";
    }
    if (word(0) && !strcmp(word(0), "rev")) {
        a.rev = true;
        i += 1;
    }
    return nullptr;
}
}  // namespace

AxisConfig default_a4988() {
    AxisConfig a;
    a.type = AxisType::A4988;
    a.step = 3;
    a.dir = 4;
    a.enable = 2;
    return a;
}

AxisConfig default_uln2003(bool half) {
    AxisConfig a;
    a.type = AxisType::Uln2003;
    a.coil = 6;
    a.half = half;
    return a;
}

bool usable(int pin) { return (pin >= 0 && pin <= 22) || (pin >= 26 && pin <= 28); }

int pins(const AxisConfig& a, int out[6]) {
    int n = 0;
    if (a.type == AxisType::A4988) {
        out[n++] = a.step;
        out[n++] = a.dir;
        if (a.enable >= 0) out[n++] = a.enable;
    } else if (a.type == AxisType::Uln2003) {
        for (int k = 0; k < 4; ++k) out[n++] = a.coil + k;
    }
    return n;
}

const char* parse(const char* const* words, int count, Machine& out) {
    Machine m;
    bool seen[2] = {false, false};
    int i = 0;
    while (i < count) {
        const char* name = words[i];
        const int axis = !strcmp(name, "x") ? 0 : !strcmp(name, "y") ? 1 : -1;
        if (axis < 0) return "usage: axes x DRIVER ... [y DRIVER ...]";
        if (seen[axis]) return "each axis once";
        seen[axis] = true;
        ++i;
        if (const char* error = parse_axis(words, count, i, m.axis[axis])) return error;
    }
    if (m.axis[0].type == AxisType::None) return "x needs a driver";
    if (const char* error = check(m)) return error;
    out = m;
    return nullptr;
}

const char* check(const Machine& m) {
    int all[12], owner[12], n = 0;
    for (int axis = 0; axis < 2; ++axis) {
        const AxisConfig& a = m.axis[axis];
        int p[6];
        const int count = pins(a, p);
        for (int k = 0; k < count; ++k) {
            if (!usable(p[k])) {
                return a.type == AxisType::Uln2003 ? "ULN2003 pins IN1..IN1+3 must be GPIO 0-22 or 26-28"
                                                   : "pins must be GPIO 0-22 or 26-28";
            }
            for (int j = 0; j < n; ++j) {
                if (all[j] != p[k]) continue;
                // Two A4988s may share one EN pin, if both use it the same way.
                const AxisConfig& b = m.axis[owner[j]];
                const bool shared_enable = owner[j] != axis && a.type == AxisType::A4988 &&
                                           b.type == AxisType::A4988 && p[k] == a.enable &&
                                           p[k] == b.enable && a.enable_low == b.enable_low;
                if (!shared_enable) return "a pin is used twice";
            }
            all[n] = p[k];
            owner[n++] = axis;
        }
    }
    return nullptr;
}

void format(const Machine& m, char* out, size_t size) {
    size_t used = 0;
    out[0] = 0;
    const auto add = [&](const char* text) {
        const int w = snprintf(out + used, size - used, "%s%s", used ? " " : "", text);
        if (w > 0) used = used + static_cast<size_t>(w) < size ? used + w : size - 1;
    };
    for (int axis = 0; axis < 2; ++axis) {
        const AxisConfig& a = m.axis[axis];
        if (axis == 1 && a.type == AxisType::None) break;
        char text[48];
        add(axis ? "y" : "x");
        if (a.type == AxisType::A4988) {
            char en[16] = "-";
            if (a.enable >= 0) snprintf(en, sizeof en, "%s%d", a.enable_low ? "!" : "", a.enable);
            snprintf(text, sizeof text, "a4988 %d %d %s", a.step, a.dir, en);
        } else if (a.type == AxisType::Uln2003) {
            snprintf(text, sizeof text, "uln2003 %d %s", a.coil, a.half ? "half" : "full");
        } else {
            snprintf(text, sizeof text, "none");
        }
        add(text);
        if (a.rev) add("rev");
    }
}
}  // namespace machine
