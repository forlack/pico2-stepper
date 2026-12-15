#include "gcode.hpp"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace gcode {
namespace {
const Kinematics kCartesian;
constexpr const char* kOtherAxes = "XYZEABCUVW";

// Python's str.isspace() for ASCII, as gcode.py's strip() and \s use it.
bool is_space(char c) { return c == ' ' || (c >= '\t' && c <= '\r') || (c >= 0x1c && c <= 0x1f); }
bool is_digit(char c) { return c >= '0' && c <= '9'; }

// "16,000,000" for 16000000.4, as Python's {:,.0f}.
void with_commas(double value, char* out, size_t size) {
    char digits[48];
    snprintf(digits, sizeof digits, "%.0f", value);
    const char* d = digits;
    size_t used = 0;
    if (*d == '-') out[used++] = *d++;
    const size_t count = strlen(d);
    for (size_t i = 0; i < count && used + 2 < size; ++i) {
        if (i && (count - i) % 3 == 0) out[used++] = ',';
        out[used++] = d[i];
    }
    out[used] = 0;
}
}  // namespace

Parser::Parser(const Settings& settings, Output& out)
    : s_(settings), out_(out), kin_(settings.kinematics ? settings.kinematics : &kCartesian) {
    axes_[0] = 'X';
    axes_[1] = s_.axes == 2 ? 'Y' : 0;
    axes_[2] = 0;
    size_t n = 0;
    for (const char* c = kOtherAxes; *c; ++c) {
        if (!strchr(axes_, *c)) others_[n++] = *c;
    }
    others_[n] = 0;
    double motors[kMaxAxes];
    for (int i = 0; i < s_.axes; ++i) {
        const double k = s_.steps_per_mm[i];
        tops_[i] = std::fmin(s_.max_speed[i] * k, s_.limits.max_speed) / k;
        planned_[i] = s_.start_steps[i];
        motors[i] = s_.start_steps[i] / k;
    }
    kin_->from_motors(motors, position_, s_.axes);
    top_ = tops_[0] * s_.steps_per_mm[0];
}

double Parser::end_mm(int axis) const { return planned_[axis] / s_.steps_per_mm[axis]; }

Status Parser::fail(const char* format, ...) {
    va_list args;
    va_start(args, format);
    vsnprintf(message_, sizeof message_, format, args);
    va_end(args);
    return Status::Error;
}

Status Parser::line(const char* text) {
    // Comments: everything after ;, and (...) with no brackets inside.
    size_t n = 0;
    while (text[n] && text[n] != ';' && text[n] != '\n') ++n;
    if (n > static_cast<size_t>(kMaxLine)) return fail("the line is too long (the limit is %d characters)", kMaxLine);
    char line[kMaxLine + 1];
    size_t m = 0;
    for (size_t i = 0; i < n;) {
        if (text[i] == '(') {
            size_t j = i + 1;
            while (j < n && text[j] != '(' && text[j] != ')') ++j;
            if (j < n && text[j] == ')') {
                line[m++] = ' ';
                i = j + 1;
                continue;
            }
        }
        line[m++] = text[i++];
    }
    line[m] = 0;
    if (strpbrk(line, "()")) return fail("a comment bracket isn't closed");
    if (char* star = strchr(line, '*')) *star = 0;  // a checksum
    char* start = line;
    while (*start && is_space(*start)) ++start;
    size_t length = strlen(start);
    while (length && is_space(start[length - 1])) start[--length] = 0;
    for (char* c = start; *c; ++c) {
        if (*c >= 'a' && *c <= 'z') *c = static_cast<char>(*c - 'a' + 'A');
    }
    if (!length || !strcmp(start, "%")) return Status::Ok;
    if (*start == '$') {  // a controller setting, such as GRBL's
        if (!s_.x_only) return fail("$ commands aren't supported");
        ++skipped_;
        return Status::Ok;
    }

    // Words: a letter, then a number.
    struct Word { char letter; double value; };
    Word words[kMaxWords];
    int count = 0;
    for (size_t at = 0; at < length;) {
        size_t i = at;
        const bool letter = start[i] >= 'A' && start[i] <= 'Z';
        if (letter) ++i;
        while (letter && i < length && is_space(start[i])) ++i;
        const size_t number = i;
        if (i < length && (start[i] == '-' || start[i] == '+')) ++i;
        size_t digits = 0;
        while (i < length && is_digit(start[i])) ++i, ++digits;
        if (digits) {
            if (i < length && start[i] == '.') ++i;
            while (i < length && is_digit(start[i])) ++i;
        } else if (i + 1 < length && start[i] == '.' && is_digit(start[i + 1])) {
            ++i;
            while (i < length && is_digit(start[i])) ++i;
        } else {
            i = 0;  // no number
        }
        if (!letter || !i) return fail("can't read '%.20s'", start + at);
        if (count == kMaxWords) return fail("too many words (the limit is %d)", kMaxWords);
        char text_number[64];
        snprintf(text_number, sizeof text_number, "%.*s", static_cast<int>(i - number), start + number);
        words[count++] = {start[at], strtod(text_number, nullptr)};
        while (i < length && is_space(start[i])) ++i;
        at = i;
    }
    int first = words[0].letter == 'N' ? 1 : 0;  // a line number

    // Values by letter, in the order they first appear, as a Python dict keeps them.
    double values[26];
    bool has[26] = {};
    char order[27];
    int letters = 0, commands = 0;
    char duplicate = 0;
    for (int w = first; w < count; ++w) {
        const char l = words[w].letter;
        if (l == 'G' || l == 'M') {
            ++commands;
            continue;
        }
        if (has[l - 'A']) duplicate = l;
        else order[letters++] = l;
        has[l - 'A'] = true;
        values[l - 'A'] = words[w].value;
    }
    order[letters] = 0;
    if (duplicate) return fail("%c is used twice", duplicate);
    const auto value = [&](char l) { return values[l - 'A']; };
    const auto given = [&](char l) { return has[l - 'A']; };
    bool left_out = false;

    // Read every command before acting on any, so a bad line does nothing.
    enum Action { None, MoveTo, Set, Pause, End } action = None;
    bool new_relative = relative_;
    int new_motion = motion_;
    for (int w = first; w < count; ++w) {
        const char l = words[w].letter;
        const double v = words[w].value;
        if (l != 'G' && l != 'M') continue;
        char code[40];
        snprintf(code, sizeof code, "%c%g", l, v);
        const auto is = [&](const char* name) { return !strcmp(code, name); };
        Action chosen = None;
        if (l == 'G' && (v == 0 || v == 1)) {
            new_motion = static_cast<int>(v);
            chosen = MoveTo;
        } else if (is("G90") || is("G91")) {
            new_relative = is("G91");
        } else if (is("G21")) {
        } else if (is("G92") || (is("G10") && given('L') && value('L') == 20)) {
            chosen = Set;
        } else if (is("G4")) {
            chosen = Pause;
        } else if (is("M2") || is("M30")) {
            chosen = End;
        } else if (is("G28")) {
            return fail("G28 needs a home switch, and there isn't one");
        } else if (is("G2") || is("G3")) {
            return fail("%s (an arc) isn't supported", code);
        } else if (is("G20")) {
            return fail("G20 (inches) isn't supported, only millimetres");
        } else if (is("M17") || is("M18") || is("M84")) {
            if (!s_.x_only) return fail("%s: G-code can't turn the driver on or off. Use the buttons", code);
            left_out = true;
        } else if (l == 'M' && s_.x_only) {
            left_out = true;
        } else {
            return fail("%s isn't supported", code);
        }
        if (chosen) {
            if (action) return fail("only one of move, set position, pause or end is allowed on a line");
            action = chosen;
        }
    }
    if (left_out && !action) {  // an M code's values belong to it
        ++skipped_;
        relative_ = new_relative;
        motion_ = new_motion;
        return Status::Ok;
    }
    if (!commands && letters) action = MoveTo;  // e.g. just "X10": carry on with G0 or G1

    char allowed[8] = "";
    if (action == MoveTo) snprintf(allowed, sizeof allowed, "%sF", axes_);
    else if (action == Set) snprintf(allowed, sizeof allowed, "%s%s", axes_, given('L') ? "LP" : "");
    else if (action == Pause) snprintf(allowed, sizeof allowed, "PS");
    char extra[27];
    int extras = 0;
    for (int i = 0; i < letters; ++i) {
        if (!strchr(allowed, order[i])) extra[extras++] = order[i];
    }
    if (extras && s_.x_only && (action == MoveTo || action == Set)) {
        bool all_other_axes = true;
        for (int i = 0; i < extras; ++i) all_other_axes &= strchr(others_, extra[i]) != nullptr;
        if (all_other_axes) {
            extras = 0;
            left_out = true;
        } else {
            int kept = 0;
            for (int i = 0; i < extras; ++i) {
                if (!strchr(others_, extra[i])) extra[kept++] = extra[i];
            }
            extras = kept;
        }
    }
    if (extras) {
        for (int i = 0; i < extras; ++i) {
            if (strchr(others_, extra[i])) {
                return fail("%c isn't supported. %s", extra[i],
                            s_.axes == 2 ? "Only X and Y can move (see X/Y only)"
                                         : "Only X can move (see X only)");
            }
        }
        return fail("%c doesn't belong on this line", extra[0]);
    }
    if (given('F') && !(value('F') > 0)) return fail("F must be more than 0");
    relative_ = new_relative;
    motion_ = new_motion;
    skipped_ += left_out;

    if (action == End) return Status::End;
    if (action == Set) {
        bool any = false;
        for (int i = 0; i < s_.axes; ++i) {
            if (!given(axes_[i])) continue;
            offset_[i] = position_[i] - value(axes_[i]);
            any = true;
        }
        if (!any && !s_.x_only) return fail(s_.axes == 2 ? "X or Y is missing" : "X is missing");
    } else if (action == Pause) {
        if (letters != 1 || value(order[0]) < 0) {
            return fail("G4 needs either P (milliseconds) or S (seconds), 0 or more");
        }
        const double seconds = given('P') ? value('P') / 1000 : value('S');
        if (seconds > 3600) return fail("the longest pause is an hour");
        out_.pause(seconds);
    } else if (action == MoveTo) {
        double axis_values[kMaxAxes];
        bool axis_given[kMaxAxes];
        for (int i = 0; i < s_.axes; ++i) {
            axis_given[i] = given(axes_[i]);
            axis_values[i] = axis_given[i] ? value(axes_[i]) : 0;
        }
        if (given('F')) feed_ = value('F') / 60;
        return move(axis_values, axis_given);
    }
    return Status::Ok;
}

Status Parser::move(const double values[], const bool has[]) {
    const int axes = s_.axes;
    bool any = false;
    for (int i = 0; i < axes; ++i) any |= has[i];
    if (!any) return Status::Ok;
    if (motion_ < 0) return fail("there's no G0 or G1 yet");
    if (feed_ < 0 && motion_ == 1) return fail("G1 needs an F (mm/min) first");
    double target[kMaxAxes], from[kMaxAxes];
    for (int i = 0; i < axes; ++i) {
        from[i] = position_[i];
        target[i] = !has[i] ? position_[i] : relative_ ? position_[i] + values[i] : values[i] + offset_[i];
    }
    const bool linear = kin_->linear();
    const int pieces = linear ? 1 : std::max(1, kin_->segments(from, target, axes));
    const int64_t longest = axes == 2 ? s_.limits.max_xy_steps : s_.limits.max_steps;
    double last_motors[kMaxAxes];
    if (!linear) kin_->to_motors(from, last_motors, axes);
    for (int piece = 1; piece <= pieces; ++piece) {
        double end[kMaxAxes], motors[kMaxAxes];
        for (int i = 0; i < axes; ++i) {
            end[i] = piece == pieces ? target[i] : from[i] + (target[i] - from[i]) * piece / pieces;
        }
        if (!kin_->to_motors(end, motors, axes)) return fail("this point can't be reached");
        int64_t new_planned[kMaxAxes], steps[kMaxAxes];
        double mm[kMaxAxes];
        bool moved = false;
        double biggest = 0;
        for (int i = 0; i < axes; ++i) {
            const double k = s_.steps_per_mm[i];
            new_planned[i] = static_cast<int64_t>(std::nearbyint(motors[i] * k));
            steps[i] = new_planned[i] - planned_[i];
            mm[i] = steps[i] / k;
            moved |= steps[i] != 0;
            biggest = std::fmax(biggest, k);
        }
        for (int i = 0; i < axes; ++i) {
            if (steps[i] > longest || steps[i] < -longest) {
                char limit[40];
                with_commas(longest / biggest, limit, sizeof limit);
                return fail("this move is too long (the limit is %s mm)", limit);
            }
        }
        // The most the path can go without any axis going over its own max speed.
        const double length = axes == 2 ? std::hypot(mm[0], mm[1]) : std::fabs(mm[0]);
        double cap = 0;
        bool capped = false;
        for (int i = 0; i < axes; ++i) {
            if (!steps[i]) continue;
            const double c = tops_[i] * length / std::fabs(mm[i]);
            cap = capped ? std::fmin(cap, c) : c;
            capped = true;
        }
        if (!capped) cap = tops_[0];
        if (s_.path_speed > 0) cap = std::fmin(cap, s_.path_speed);
        // Along the motors' path, F is faster or slower than along the drawn line.
        double ratio = 1;
        if (!linear) {
            double drawn = 0, travelled = 0;
            for (int i = 0; i < axes; ++i) {
                const double a = (end[i] - position_[i]), b = motors[i] - last_motors[i];
                drawn += a * a;
                travelled += b * b;
            }
            if (drawn > 0) ratio = std::sqrt(travelled / drawn);
        }
        const double speed = (feed_ < 0 ? cap : feed_ * ratio) * s_.steps_per_mm[0];
        if (speed < 1) return fail("F is too slow (under 1 microstep/s)");
        bool moving = false;
        for (int i = 0; i < axes; ++i) moving |= std::fabs(end[i] - position_[i]) > 1e-9;
        for (int i = 0; i < axes; ++i) {
            position_[i] = end[i];
            last_motors[i] = motors[i];
        }
        if (!moved) {
            too_short_ += moving;
            continue;
        }
        const double limit = axes == 2 ? std::fmin(cap * s_.steps_per_mm[0], s_.limits.max_path_speed) : top_;
        Move out{};
        for (int i = 0; i < axes; ++i) {
            out.steps[i] = static_cast<int32_t>(steps[i]);
            planned_[i] = new_planned[i];
        }
        out.slowed = speed > limit * (1 + 1e-9);
        out.speed = std::fmin(speed, limit);
        out_.move(out);
    }
    return Status::Ok;
}
}  // namespace gcode
