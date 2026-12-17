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

// 10^0 .. 10^22: every one exact as a double.
constexpr double kPowers[] = {1e0,  1e1,  1e2,  1e3,  1e4,  1e5,  1e6,  1e7,  1e8,  1e9,  1e10, 1e11,
                              1e12, 1e13, 1e14, 1e15, 1e16, 1e17, 1e18, 1e19, 1e20, 1e21, 1e22};
}  // namespace

double read_number(const char* text, size_t length) {
    // With 15 significant digits or fewer, the digits make a whole number below 2^53, exact as
    // a double, and so is 10^decimals up to 10^22: one division rounds correctly, as strtod
    // does (Clinger's fast path). Anything else goes to strtod.
    size_t i = 0;
    const bool negative = length && text[0] == '-';
    if (length && (text[0] == '-' || text[0] == '+')) ++i;
    uint64_t whole = 0;
    int significant = 0, decimals = 0;
    bool point = false, fast = true;
    for (; i < length; ++i) {
        if (text[i] == '.') {
            point = true;
            continue;
        }
        if (whole || text[i] != '0') ++significant;
        if (significant > 15) {
            fast = false;
            break;
        }
        whole = whole * 10 + static_cast<uint64_t>(text[i] - '0');
        decimals += point;
    }
    if (fast && decimals <= 22) {
        const double v = static_cast<double>(whole) / kPowers[decimals];
        return negative ? -v : v;
    }
    char copy[64];
    snprintf(copy, sizeof copy, "%.*s", static_cast<int>(length), text);
    return strtod(copy, nullptr);
}

void code_name(char letter, double value, char* out, size_t size) {
    // %g prints a whole number below a million as plain digits. -0 keeps its sign, so it
    // goes the slow way.
    const double magnitude = std::fabs(value);
    if (magnitude < 1e6 && magnitude == std::floor(magnitude) && !(value == 0 && std::signbit(value))) {
        char digits[8];
        int n = 0;
        for (long w = std::labs(static_cast<long>(value)); n == 0 || w; w /= 10) digits[n++] = static_cast<char>('0' + w % 10);
        size_t at = 0;
        if (at + 1 < size) out[at++] = letter;
        if (value < 0 && at + 1 < size) out[at++] = '-';
        while (n && at + 1 < size) out[at++] = digits[--n];
        out[at] = 0;
        return;
    }
    snprintf(out, size, "%c%g", letter, value);
}

namespace {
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
        if (!strchr(axes_, *c) && !(s_.pen && *c == 'Z')) others_[n++] = *c;
    }
    pen_down_ = s_.pen_down;
    others_[n] = 0;
    real motors[kMaxAxes];
    for (int i = 0; i < s_.axes; ++i) {
        const real k = spm_[i] = real(s_.steps_per_mm[i]);
        tops_[i] = std::fmin(real(s_.max_speed[i]) * k, real(s_.limits.max_speed)) / k;
        planned_[i] = s_.start_steps[i];
        motors[i] = real(s_.start_steps[i]) / k;
    }
    real xy[kMaxAxes];
    kin_->from_motors(motors, xy, s_.axes);
    for (int i = 0; i < s_.axes; ++i) position_[i] = xy[i];
    top_ = tops_[0] * spm_[0];
    path_speed_ = real(s_.path_speed);
    max_path_speed_ = real(s_.limits.max_path_speed);
}

void Parser::set_pen(bool down) {
    if (down == pen_down_) return;
    pen_down_ = down;
    out_.pen(down);
}

void Parser::command_pen(bool down) {
    if (s_.pen) set_pen(down);
}

Status Parser::command_pause(double seconds) {
    if (seconds < 0) return fail("G4 needs either P (milliseconds) or S (seconds), 0 or more");
    if (seconds > 3600) return fail("the longest pause is an hour");
    out_.pause(seconds);
    return Status::Ok;
}

Status Parser::move_xy(bool rapid, double x, double y, bool has_feed, double feed_mm_min) {
    if (has_feed) {
        if (!(feed_mm_min > 0)) return fail("F must be more than 0");
        feed_ = real(feed_mm_min / 60);
    }
    relative_ = false;
    motion_ = rapid ? 0 : 1;
    const double values[kMaxAxes] = {x, y};
    const bool has[kMaxAxes] = {true, s_.axes == 2};
    return move(values, has);
}

void Parser::set_origin(double x, double y) {
    offset_[0] = position_[0] - x;
    if (s_.axes == 2) offset_[1] = position_[1] - y;
}

void Parser::set_position(const int64_t steps[], bool pen_down) {
    real motors[kMaxAxes];
    for (int i = 0; i < s_.axes; ++i) {
        planned_[i] = steps[i];
        motors[i] = real(steps[i]) / spm_[i];
    }
    real xy[kMaxAxes];
    kin_->from_motors(motors, xy, s_.axes);
    for (int i = 0; i < s_.axes; ++i) position_[i] = xy[i];
    pen_down_ = pen_down;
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
        words[count++] = {start[at], read_number(start + number, i - number)};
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
    enum Action { None, MoveTo, Set, Pause, End, Pen } action = None;
    bool pen_down = false;
    bool new_relative = relative_;
    int new_motion = motion_;
    for (int w = first; w < count; ++w) {
        const char l = words[w].letter;
        const double v = words[w].value;
        if (l != 'G' && l != 'M') continue;
        char code[40];
        code_name(l, v, code, sizeof code);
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
        } else if (s_.pen && (is("M3") || is("M4") || is("M5"))) {
            chosen = Pen;
            pen_down = !is("M5");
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
            if (action) return fail("only one of move, set position, pause, pen or end is allowed on a line");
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

    // strcat, not snprintf: the ESP32's printf costs tens of microseconds a call.
    char allowed[16] = "";
    const char* z = s_.pen ? "Z" : "";
    if (action == MoveTo || action == Set) {
        strcpy(allowed, axes_);
        if (action == MoveTo) strcat(allowed, "F");
        strcat(allowed, z);
        if (action == Set && given('L')) strcat(allowed, "LP");
    }
    if (action == Pause) strcpy(allowed, "PS");
    if (action == Pen) strcpy(allowed, "S");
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
        if (s_.pen && given('Z')) {
            z_ = value('Z');
            any = true;
        }
        if (!any && !s_.x_only) return fail(s_.axes == 2 ? "X or Y is missing" : "X is missing");
    } else if (action == Pen) {
        set_pen(pen_down && !(given('S') && value('S') == 0));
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
        if (given('F')) feed_ = real(value('F') / 60);
        if (s_.pen && given('Z')) {
            z_ = relative_ ? z_ + value('Z') : value('Z');
            set_pen(z_ <= 0);
        }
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
    real from_real[kMaxAxes], target_real[kMaxAxes];
    for (int i = 0; i < axes; ++i) {
        from[i] = position_[i];
        target[i] = !has[i] ? position_[i] : relative_ ? position_[i] + values[i] : values[i] + offset_[i];
        from_real[i] = real(from[i]);
        target_real[i] = real(target[i]);
    }
    const bool linear = kin_->linear();
    int pieces = linear ? 1 : std::max(1, kin_->segments(from_real, target_real, axes));
    if (s_.max_segments > 0) pieces = std::min(pieces, s_.max_segments);
    const int64_t longest = axes == 2 ? s_.limits.max_xy_steps : s_.limits.max_steps;
    real last_motors[kMaxAxes];
    if (!linear && !kin_->to_motors(from_real, last_motors, axes)) return fail("this point can't be reached");
    for (int piece = 1; piece <= pieces; ++piece) {
        double end[kMaxAxes];
        real end_real[kMaxAxes], motors[kMaxAxes];
        for (int i = 0; i < axes; ++i) {
            end[i] = piece == pieces ? target[i] : from[i] + (target[i] - from[i]) * piece / pieces;
            end_real[i] = real(end[i]);
        }
        if (!kin_->to_motors(end_real, motors, axes)) return fail("this point can't be reached");
        int64_t new_planned[kMaxAxes], steps[kMaxAxes];
        real mm[kMaxAxes];
        bool moved = false;
        double biggest = 0;
        for (int i = 0; i < axes; ++i) {
            const real k = spm_[i];
            new_planned[i] = static_cast<int64_t>(std::nearbyint(motors[i] * k));
            steps[i] = new_planned[i] - planned_[i];
            mm[i] = real(steps[i]) / k;
            moved |= steps[i] != 0;
            biggest = std::fmax(biggest, double(k));
        }
        for (int i = 0; i < axes; ++i) {
            if (steps[i] > longest || steps[i] < -longest) {
                char limit[40];
                with_commas(double(longest) / biggest, limit, sizeof limit);
                return fail("this move is too long (the limit is %s mm)", limit);
            }
        }
        // The most the path can go without any axis going over its own max speed.
        // sqrt of the sum of squares, not hypot: gcode.py's numpy has no float32 hypot.
        const real length = axes == 2 ? std::sqrt(mm[0] * mm[0] + mm[1] * mm[1]) : std::fabs(mm[0]);
        real cap = 0;
        bool capped = false;
        for (int i = 0; i < axes; ++i) {
            if (!steps[i]) continue;
            const real c = tops_[i] * length / std::fabs(mm[i]);
            cap = capped ? std::fmin(cap, c) : c;
            capped = true;
        }
        if (!capped) cap = tops_[0];
        if (path_speed_ > 0) cap = std::fmin(cap, path_speed_);
        // Along the motors' path, F is faster or slower than along the drawn line.
        real ratio = 1;
        if (!linear) {
            real drawn = 0, travelled = 0;
            for (int i = 0; i < axes; ++i) {
                const real a = real(end[i] - position_[i]), b = motors[i] - last_motors[i];
                drawn += a * a;
                travelled += b * b;
            }
            if (drawn > 0) ratio = std::sqrt(travelled / drawn);
        }
        const real speed = (feed_ < 0 ? cap : feed_ * ratio) * spm_[0];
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
        const real limit = axes == 2 ? std::fmin(cap * spm_[0], max_path_speed_) : top_;
        Move out{};
        for (int i = 0; i < axes; ++i) {
            out.steps[i] = static_cast<int32_t>(steps[i]);
            planned_[i] = new_planned[i];
        }
        out.slowed = speed > limit * real(1 + 1e-5);  // a rounding's worth over isn't slowed
        out.speed = std::fmin(speed, limit);
        out_.move(out);
    }
    return Status::Ok;
}
}  // namespace gcode
