#include "machine.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

bool Machine::has_motion() const { return max_velocity > 0; }  // parse() checked the axes

double Machine::axis_velocity(int i) const {
    const double own = axis[i].max_velocity;
    return own > 0 && own < max_velocity ? own : max_velocity;
}

double Machine::accel() const {
    double a = max_accel;
    for (const AxisConfig& c : axis) {
        if (c.type != AxisType::None && c.max_accel > 0 && c.max_accel < a) a = c.max_accel;
    }
    return a;
}

double Machine::cap_speed(double dx, double dy, double speed, double y_weight) const {
    if (!has_motion()) return speed;
    if (!xy()) dy = 0;
    const double kx = axis[0].steps_per_mm(), ky = xy() ? axis[1].steps_per_mm() : 1;
    const double length = std::hypot(dx, y_weight * dy);  // weighted microsteps
    const double mm = std::hypot(dx / kx, dy / ky);
    if (!(length > 0) || !(mm > 0)) return speed;
    double cap = max_velocity * length / mm;
    if (dx) cap = std::fmin(cap, axis_velocity(0) * kx * length / std::fabs(dx));
    if (dy) cap = std::fmin(cap, axis_velocity(1) * ky * length / std::fabs(dy));
    return std::fmin(speed, cap);
}

double Machine::cap_accel(double a, double y_weight) const {
    if (!has_motion()) return a;
    // Weighted microsteps per mm are fewest along one of the axes.
    double per_mm = axis[0].steps_per_mm();
    if (xy()) per_mm = std::fmin(per_mm, y_weight * axis[1].steps_per_mm());
    return std::fmin(a, accel() * per_mm);
}

namespace machine {
namespace {
bool parse_number(const char* text, double& out) {
    if (!text || !*text) return false;
    char* end;
    out = strtod(text, &end);
    return !*end && out > 0 && out < 1e9;
}

bool parse_signed(const char* text, double& out) {
    if (!text || !*text) return false;
    char* end;
    out = strtod(text, &end);
    return !*end && out > -1e6 && out < 1e6;
}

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
    char* save = nullptr;  // for strtok_r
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
        const char* pins = word(1);
        bool ok = pins && mode && (!strcmp(mode, "half") || !strcmp(mode, "full"));
        if (ok && strchr(pins, ',')) {  // four pins, IN1 first
            char list[48];
            snprintf(list, sizeof list, "%s", pins);
            int k = 0;
            for (char* p = strtok_r(list, ",", &save); p; p = strtok_r(nullptr, ",", &save)) {
                if (k == 4 || !parse_pin(p, a.coils[k])) { ok = false; break; }
                ++k;
            }
            ok = ok && k == 4;
            a.coil = a.coils[0];
        } else if (ok) {
            ok = parse_pin(pins, a.coil);
            for (int k = 0; k < 4; ++k) a.coils[k] = a.coil + k;
        }
        if (!ok) return "usage: uln2003 IN1|P1,P2,P3,P4 half|full [rev]";
        a.half = !strcmp(mode, "half");
        i += 3;
    } else {
        return "driver is a4988, uln2003 or none";
    }
    if (word(0) && !strcmp(word(0), "rev")) {
        a.rev = true;
        i += 1;
    }
    // Motion: name and number pairs, in any order.
    while (word(0) && word(1)) {
        double* to = !strcmp(word(0), "steps") ? &a.steps_per_turn
                   : !strcmp(word(0), "mm")    ? &a.rotation_distance
                   : !strcmp(word(0), "vel")   ? &a.max_velocity
                   : !strcmp(word(0), "acc")   ? &a.max_accel : nullptr;
        if (!to) break;
        if (!parse_number(word(1), *to)) return "steps, mm, vel and acc need a number above 0";
        i += 2;
    }
    if ((a.steps_per_turn > 0) != (a.rotation_distance > 0)) return "steps and mm go together";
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
    for (int k = 0; k < 4; ++k) a.coils[k] = 6 + k;
    a.half = half;
    return a;
}

bool pico_usable(int pin) { return (pin >= 0 && pin <= 22) || (pin >= 26 && pin <= 28); }

namespace {
BoardRules rules = {pico_usable, true, "pins must be GPIO 0-22 or 26-28"};
}

void set_board(const BoardRules& r) { rules = r; }
const BoardRules& board() { return rules; }
bool usable(int pin) { return rules.usable(pin); }

int pins(const AxisConfig& a, int out[6]) {
    int n = 0;
    if (a.type == AxisType::A4988) {
        out[n++] = a.step;
        out[n++] = a.dir;
        if (a.enable >= 0) out[n++] = a.enable;
    } else if (a.type == AxisType::Uln2003) {
        for (int k = 0; k < 4; ++k) out[n++] = a.coils[k];
    }
    return n;
}

const char* parse(const char* const* words, int count, Machine& out) {
    Machine m;
    bool seen[2] = {false, false};
    int i = 0;
    bool trailing = false;  // max, wall or pen seen: no more axes
    bool seen_max = false;
    while (i < count) {
        const char* name = words[i];
        const auto word = [&](int k) { return i + k < count ? words[i + k] : nullptr; };
        if (!strcmp(name, "max")) {  // [printer]'s limits
            if (seen_max || !parse_number(word(1), m.max_velocity) || !parse_number(word(2), m.max_accel) ||
                !parse_number(word(3), m.corner)) {
                return "usage: max VELOCITY ACCEL CORNER, after the axes";
            }
            seen_max = trailing = true;
            i += 4;
            continue;
        }
        if (!strcmp(name, "wall")) {  // [wallplotter]
            double v[5];
            bool ok = !m.wall.on;
            for (int k = 0; k < 5 && ok; ++k) ok = parse_signed(word(k + 1), v[k]);
            if (!ok) return "usage: wall LEFT_X LEFT_Y RIGHT_X RIGHT_Y SEGMENT, after the axes";
            m.wall.on = true;
            m.wall.left[0] = v[0], m.wall.left[1] = v[1], m.wall.right[0] = v[2], m.wall.right[1] = v[3];
            m.wall.segment = v[4];
            trailing = true;
            i += 6;
            continue;
        }
        if (!strcmp(name, "pen")) {  // [pen]
            if (m.pen.pin >= 0 || !parse_pin(word(1), m.pen.pin) || !parse_number(word(2), m.pen.up_us) ||
                !parse_number(word(3), m.pen.down_us) || !parse_signed(word(4), m.pen.wait_ms)) {
                return "usage: pen PIN UP_US DOWN_US WAIT_MS, after the axes";
            }
            trailing = true;
            i += 5;
            continue;
        }
        if (trailing) return "usage: max VELOCITY ACCEL CORNER, after the axes (and wall, pen)";
        const int axis = !strcmp(name, "x") ? 0 : !strcmp(name, "y") ? 1 : -1;
        if (axis < 0) return "usage: axes x DRIVER ... [y DRIVER ...]";
        if (seen[axis]) return "each axis once";
        seen[axis] = true;
        ++i;
        if (const char* error = parse_axis(words, count, i, m.axis[axis])) return error;
    }
    if (m.axis[0].type == AxisType::None) return "x needs a driver";
    if (m.max_velocity > 0) {
        for (const AxisConfig& a : m.axis) {
            if (a.type != AxisType::None && !(a.steps_per_turn > 0)) return "max needs steps and mm for each axis";
        }
    }
    if (m.wall.on) {
        const WallConfig& w = m.wall;
        if (!m.xy() || !(m.max_velocity > 0)) return "a wall plotter needs X and Y with steps, mm and max";
        if (!(w.left[0] < 0 && w.right[0] > 0 && w.left[1] > 0 && w.right[1] > 0)) {
            return "home must be below the anchors and between them";
        }
        if (!(w.segment >= 0.1 && w.segment <= 1000)) return "segment length must be 0.1 to 1000 mm";
    }
    if (m.pen.pin >= 0) {
        const PenConfig& p = m.pen;
        const auto pulse = [](double us) { return us >= kMinPulseUs && us <= kMaxPulseUs; };
        if (!pulse(p.up_us) || !pulse(p.down_us)) return "pen pulse widths must be 400 to 2600 us";
        if (!(p.wait_ms >= 0 && p.wait_ms <= 10000)) return "pen wait must be 0 to 10000 ms";
    }
    if (const char* error = check(m)) return error;
    out = m;
    return nullptr;
}

const char* check(const Machine& m) {
    int all[12], owner[12], n = 0;
    for (int axis = 0; axis < 2; ++axis) {
        const AxisConfig& a = m.axis[axis];
        if (a.type == AxisType::Uln2003 && rules.coils_in_a_row) {
            for (int k = 0; k < 4; ++k) {
                if (a.coils[k] != a.coil + k) return "ULN2003 pins must be four in a row on this board";
            }
        }
        int p[6];
        const int count = pins(a, p);
        for (int k = 0; k < count; ++k) {
            if (!usable(p[k])) {
                return a.type == AxisType::Uln2003 && rules.coils_in_a_row
                           ? "ULN2003 pins IN1..IN1+3 must be GPIO 0-22 or 26-28"
                           : rules.pin_error;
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
    if (m.pen.pin >= 0) {
        if (!usable(m.pen.pin)) return rules.pin_error;
        for (int j = 0; j < n; ++j) {
            if (all[j] == m.pen.pin) return "a pin is used twice";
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
        char text[64];
        add(axis ? "y" : "x");
        if (a.type == AxisType::A4988) {
            char en[16] = "-";
            if (a.enable >= 0) snprintf(en, sizeof en, "%s%d", a.enable_low ? "!" : "", a.enable);
            snprintf(text, sizeof text, "a4988 %d %d %s", a.step, a.dir, en);
        } else if (a.type == AxisType::Uln2003) {
            bool in_a_row = true;
            for (int k = 0; k < 4; ++k) in_a_row &= a.coils[k] == a.coil + k;
            if (in_a_row) {
                snprintf(text, sizeof text, "uln2003 %d %s", a.coil, a.half ? "half" : "full");
            } else {
                snprintf(text, sizeof text, "uln2003 %d,%d,%d,%d %s", a.coils[0], a.coils[1], a.coils[2],
                         a.coils[3], a.half ? "half" : "full");
            }
        } else {
            snprintf(text, sizeof text, "none");
        }
        add(text);
        if (a.rev) add("rev");
        if (a.steps_per_turn > 0) {
            snprintf(text, sizeof text, "steps %.10g mm %.10g", a.steps_per_turn, a.rotation_distance);
            add(text);
        }
        if (a.max_velocity > 0) {
            snprintf(text, sizeof text, "vel %.10g", a.max_velocity);
            add(text);
        }
        if (a.max_accel > 0) {
            snprintf(text, sizeof text, "acc %.10g", a.max_accel);
            add(text);
        }
    }
    if (m.max_velocity > 0) {
        char text[96];
        snprintf(text, sizeof text, "max %.10g %.10g %.10g", m.max_velocity, m.max_accel, m.corner);
        add(text);
    }
    if (m.wall.on) {
        char text[96];
        snprintf(text, sizeof text, "wall %.10g %.10g %.10g %.10g %.10g", m.wall.left[0], m.wall.left[1],
                 m.wall.right[0], m.wall.right[1], m.wall.segment);
        add(text);
    }
    if (m.pen.pin >= 0) {
        char text[96];
        snprintf(text, sizeof text, "pen %d %.10g %.10g %.10g", m.pen.pin, m.pen.up_us, m.pen.down_us,
                 m.pen.wait_ms);
        add(text);
    }
}
}  // namespace machine
