// Grbl streaming in the Controller (grbl.hpp). Lines wait in a queue (fifo_) until the runner
// has room, so a sender's character counting works; realtime characters act at once.
#include "grbl.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>

#include "controller.hpp"
#include "wall_plotter.hpp"

namespace grbl {
namespace {
bool has(const char* message, const char* part) { return strstr(message, part) != nullptr; }
}  // namespace

int error_code(const char* m) {
    // Grbl 1.1's numbers (its doc/csv/error_codes_en_US.csv).
    if (has(m, "can't read") || has(m, "bracket")) return 1;   // expected command letter
    if (has(m, "longest pause")) return 2;                      // bad number format
    if (has(m, "no homing")) return 5;                          // homing not enabled
    if (has(m, "line is too long")) return 11;                  // line overflow
    if (has(m, "isn't supported") && m[0] == '$') return 3;     // $ statement not valid
    if (has(m, "only one of")) return 21;                       // modal group violation
    if (has(m, "used twice")) return 25;                        // repeated word
    if (has(m, "is missing")) return 26;                        // no axis words
    if (has(m, "needs either P")) return 28;                    // value word missing
    if (has(m, "no G0 or G1")) return 31;                       // axis words with no motion
    if (has(m, "needs an F") || has(m, "F must") || has(m, "F is too slow")) return 22;  // feed rate
    if (has(m, "can't be reached") || has(m, "too long")) return 33;  // motion target invalid
    return 20;  // unsupported or invalid command
}

bool json_command(const char* line) {
    static const char* const kWords[] = {
        "status", "params", "set", "enable", "disable", "dry", "move", "move_const", "j", "join", "axes",
        "cfg", "gcode", "g", "pen", "stop", "abort", "zero", "help", "driver", "xy", "bench", "spin",
        "profile", "bootsel"};
    while (*line == ' ' || *line == '\t') ++line;
    if (*line == '#') return true;
    size_t n = 0;
    while (line[n] && line[n] != ' ' && line[n] != '\t') ++n;
    for (const char* word : kWords) {
        if (strlen(word) == n && !strncmp(word, line, n)) return true;
    }
    return false;
}
}  // namespace grbl

// ---- Switching protocols ----

void Controller::to_grbl() {
    if (mode_ == Mode::Grbl) return;
    mode_ = Mode::Grbl;
    length_ = 0;
    overflow_ = false;
    if (runner_.active()) {  // a dashboard's program can't go on under another sender
        runner_.reset();
        if (stepper_.joined_active()) stepper_.stop();
    }
}

void Controller::to_json() {
    if (mode_ == Mode::Json) return;
    mode_ = Mode::Json;
    fifo_head_ = fifo_tail_ = 0;
    grbl_length_ = 0;
    grbl_overflow_ = false;
    if (runner_.active()) {
        runner_.reset();
        if (stepper_.joined_active()) stepper_.stop();
    }
    last_command_ = p_.now_us();
}

// ---- Input ----

void Controller::grbl_char(unsigned char c) {
    if (grbl::realtime(c)) return grbl_realtime(c);
    if (c != '\n' && c != '\r') {
        if (grbl_length_ < sizeof grbl_line_ - 1) grbl_line_[grbl_length_++] = static_cast<char>(c);
        else grbl_overflow_ = true;
        return;
    }
    grbl_line_[grbl_length_] = 0;
    const bool overflow = grbl_overflow_;
    grbl_length_ = 0;
    grbl_overflow_ = false;
    if (grbl_line_[0] == '#' || (!overflow && grbl::json_command(grbl_line_))) {
        // The dashboard: its first line is an over-long run of #, answered "line too long".
        to_json();
        last_command_ = p_.now_us();
        if (overflow) reply("line too long");
        else handle(grbl_line_);
        return;
    }
    fifo_push(overflow ? "\x01" : grbl_line_);  // \x01: an over-long line, error:11 in turn
}

bool Controller::fifo_push(const char* line) {
    const uint32_t size = static_cast<uint32_t>(strlen(line)) + 1;
    if (size > kFifo - (fifo_tail_ - fifo_head_)) return false;  // a sender that doesn't count
    for (uint32_t i = 0; i < size; ++i) fifo_[(fifo_tail_ + i) % kFifo] = line[i];
    fifo_tail_ += size;
    return true;
}

void Controller::grbl_lines() {
    const uint64_t start = p_.now_us();
    while (fifo_head_ != fifo_tail_ && p_.now_us() - start < kLineBudgetUs) {
        char line[sizeof grbl_line_];
        uint32_t n = 0;
        while (fifo_[(fifo_head_ + n) % kFifo]) {
            if (n < sizeof line - 1) line[n] = fifo_[(fifo_head_ + n) % kFifo];
            ++n;
        }
        line[n < sizeof line - 1 ? n : sizeof line - 1] = 0;
        const uint64_t start = p_.now_us(), fed = fed_us_;
        if (!grbl_line(line)) return;  // no room yet: the same line next time
        const uint64_t took = p_.now_us() - start - (fed_us_ - fed);
        perf_parse_us_ += took;
        if (took > perf_line_max_us_) perf_line_max_us_ = took;
        ++perf_lines_;
        fifo_head_ += n + 1;
    }
}

uint32_t Controller::fifo_free() const { return kFifo - (fifo_tail_ - fifo_head_); }

// ---- Replies ----

void Controller::grbl_ok() { p_.write("ok\r\n", 4); }  // no printf: one for every line

void Controller::grbl_error(const char* message) {
    out("[MSG:%s]\r\nerror:%d\r\n", message, grbl::error_code(message));
}

void Controller::grbl_banner() { out("\r\n%s\r\n[MSG:motion controller on %s]\r\n", grbl::kBanner, p_.name()); }

// ---- Lines ----

const char* Controller::grbl_stream() {
    if (!has_machine_ || !wiring_.has_motion()) return "no machine config: save one from the dashboard";
    const TimerStatus st = stepper_.status();
    if (!st.enabled && !st.moving) {  // senders never send enable; $MD turned them off
        if (const char* error = stepper_.enable()) return error;
    }
    if (runner_.streaming()) return nullptr;
    if (runner_.active()) runner_.reset();
    if (st.moving) return "busy";  // still stopping
    runner_.set_history(&history_);
    return runner_.begin(wiring_, limits_, joined_, false, nullptr, true);
}

bool Controller::grbl_line(const char* text) {
    if (text[0] == '\x01') {
        grbl_error("the line is too long (the limit is 255 characters)");
        return true;
    }
    while (*text == ' ' || *text == '\t') ++text;
    if (*text == '$') return grbl_dollar(text);
    // Blank lines and comments: ok at once, as Grbl does.
    bool blank = true;
    for (const char* c = text; *c && *c != ';' && *c != '('; ++c) blank &= *c == ' ' || *c == '\t';
    if (blank) {
        grbl_ok();
        return true;
    }
    if (const char* error = grbl_stream()) {
        if (!strcmp(error, "busy")) return false;
        grbl_error(error);
        return true;
    }
    const char* error = runner_.line(text);
    if (error && !strcmp(error, "busy")) return false;
    if (error) grbl_error(error);
    else grbl_ok();
    return true;
}

bool Controller::grbl_dollar(const char* text) {
    const auto is = [&](const char* name) { return !strcasecmp(text, name); };
    if (is("$")) {
        out("[HLP:$$ $# $G $I $N $X $MD $ME $Perf $J=line ~ ! ? ctrl-x]\r\n");
    } else if (is("$$")) {
        grbl_settings();
    } else if (is("$I")) {
        // OPT's third number is the input buffer: senders that read it (ours) count to it less one;
        // others (UGS) count to 128, which fits.
        out("[VER:1.1h.motion:]\r\n[OPT:,255,%lu]\r\n", static_cast<unsigned long>(kRxBuffer));
        char board[96];
        p_.info(board, sizeof board);
        if (board[0]) out("%s\r\n", board);
    } else if (is("$G")) {
        const gcode::Parser* p = runner_.streaming() ? runner_.parser() : nullptr;
        const double feed = p && p->feed() > 0 ? p->feed() * 60 : 0;
        out("[GC:G%d G54 G17 G21 G%d G94 M%d M9 T0 F%.0f S0]\r\n", p && p->motion() == 1 ? 1 : 0,
            p && p->relative() ? 91 : 90, pen_down_ ? 3 : 5, feed);
    } else if (is("$#")) {
        const gcode::Parser* p = runner_.streaming() ? runner_.parser() : nullptr;
        for (int n = 54; n <= 59; ++n) out("[G%d:0.000,0.000,0.000]\r\n", n);
        out("[G28:0.000,0.000,0.000]\r\n[G30:0.000,0.000,0.000]\r\n[G92:%.3f,%.3f,0.000]\r\n"
            "[TLO:0.000]\r\n[PRB:0.000,0.000,0.000:0]\r\n",
            p ? p->offset(0) : 0.0, p && wiring_.xy() ? p->offset(1) : 0.0);
    } else if (is("$N")) {
        out("$N0=\r\n$N1=\r\n");
    } else if (is("$X")) {
        // No alarms to clear: nothing locks this board.
    } else if (is("$MD") || is("$Motors/Disable") || is("$ME") || is("$Motors/Enable")) {
        // FluidNC's: motors off (to move the machine by hand) or on. Only while idle.
        if ((runner_.active() && !runner_.idle()) || stepper_.status().moving) {
            out("[MSG:%s: not idle]\r\nerror:8\r\n", text);
            return true;
        }
        const bool on = is("$ME") || is("$Motors/Enable");
        if (const char* error = on ? stepper_.enable() : stepper_.disable()) {
            grbl_error(error);
            return true;
        }
    } else if (is("$Perf")) {
        // Since the last $Perf: Grbl lines parsed, the moves they made (wall-plotter pieces),
        // parse time, and the step rings' margin (see TimerStepper::take_perf).
        const TimerStepper::Perf s = stepper_.take_perf();
        const uint32_t pieces = runner_.pushed() - perf_pushed_;
        uint64_t moves_hash, steps_hash;
        runner_.take_fingerprints(moves_hash, steps_hash);
        out("[PERF:lines=%lu,pieces=%lu,parse_us=%llu,us_per_piece=%.1f,line_max_us=%llu,lead_min_us=%lld,"
            "gap_max_us=%llu,underruns=%lu,moves_hash=%016llx,steps_hash=%016llx]\r\n",
            (unsigned long)perf_lines_, (unsigned long)pieces, (unsigned long long)perf_parse_us_,
            pieces ? (double)perf_parse_us_ / pieces : 0.0, (unsigned long long)perf_line_max_us_,
            (long long)s.lead_min_us, (unsigned long long)s.gap_max_us, (unsigned long)s.underruns,
            (unsigned long long)moves_hash, (unsigned long long)steps_hash);
        perf_parse_us_ = perf_line_max_us_ = 0;
        perf_lines_ = 0;
        perf_pushed_ = runner_.pushed();
    } else if (is("$H")) {
        grbl_error("$H: there's no homing. Put the pen at home and click Zero position");
        return true;
    } else if (!strncasecmp(text, "$J=", 3)) {
        if (const char* error = grbl_stream()) {
            if (!strcmp(error, "busy")) return false;
            grbl_error(error);
            return true;
        }
        if (!runner_.idle() || stepper_.status().moving) {
            out("[MSG:$J: not idle]\r\nerror:8\r\n");
            return true;
        }
        if (const char* error = runner_.jog(text + 3)) {
            grbl_error(error);
            return true;
        }
    } else if (text[1] >= '0' && text[1] <= '9') {
        out("[MSG:settings come from the machine config: edit it in the dashboard]\r\nerror:3\r\n");
        return true;
    } else {
        char reply[256] = "";
        bool failed = false;
        if (!p_.dollar(text, reply, sizeof reply, failed)) {
            out("[MSG:%s isn't supported]\r\nerror:3\r\n", text);
            return true;
        }
        if (reply[0]) out("[MSG:%s]\r\n", reply);
        if (failed) {
            out("error:3\r\n");
            return true;
        }
    }
    grbl_ok();
    return true;
}

void Controller::grbl_settings() {
    // Grbl's numbers, from the machine config where it has them. Read only.
    const bool m = has_machine_ && wiring_.has_motion();
    const auto axis = [&](int i, double (*value)(const Machine&, int)) {
        return m && i < (wiring_.xy() ? 2 : 1) ? value(wiring_, i) : 0.0;
    };
    out("$0=10\r\n$1=255\r\n$2=0\r\n$3=0\r\n$4=0\r\n$5=0\r\n$6=0\r\n$10=1\r\n$11=0.010\r\n$12=0.002\r\n"
        "$13=0\r\n$20=0\r\n$21=0\r\n$22=0\r\n$23=0\r\n$24=25.000\r\n$25=500.000\r\n$26=250\r\n$27=1.000\r\n"
        "$30=1000\r\n$31=0\r\n$32=0\r\n");
    for (int i = 0; i < 3; ++i) {
        out("$10%d=%.3f\r\n", i, axis(i, [](const Machine& w, int a) { return w.axis[a].steps_per_mm(); }));
    }
    for (int i = 0; i < 3; ++i) {
        out("$11%d=%.3f\r\n", i, axis(i, [](const Machine& w, int a) { return w.axis_velocity(a) * 60; }));
    }
    for (int i = 0; i < 3; ++i) out("$12%d=%.3f\r\n", i, axis(i, [](const Machine& w, int) { return w.accel(); }));
    for (int i = 0; i < 3; ++i) out("$13%d=0.000\r\n", i);
}

// ---- Realtime ----

void Controller::grbl_realtime(unsigned char c) {
    if (c == '?') {
        grbl_status();
    } else if (c == '!') {
        if (runner_.hold()) stepper_.stop();
    } else if (c == '~') {
        runner_.resume();
    } else if (c == grbl::kReset) {
        fifo_head_ = fifo_tail_ = 0;
        grbl_length_ = 0;
        grbl_overflow_ = false;
        runner_.reset();
        if (stepper_.joined_active()) stepper_.stop();
        set_pen(false);
        grbl_banner();
    } else if (c == grbl::kJogCancel) {
        if (runner_.jogging()) {
            runner_.cancel_moves();
            stepper_.stop();
        }
    }
    // Others (overrides, safety door) are taken out of the stream and ignored.
}

void Controller::grbl_status() {
    const TimerStatus s = stepper_.status();
    const char* state = "Idle";
    if (!has_machine_ || !wiring_.has_motion()) state = "Alarm";
    else if (runner_.held()) state = s.moving ? "Hold:0" : "Hold:1";
    else if (runner_.jogging()) state = "Jog";
    else if (s.moving || (runner_.active() && !runner_.idle())) state = "Run";
    double xy[2] = {0, 0};
    if (has_machine_ && wiring_.has_motion()) {
        const int axes = wiring_.xy() ? 2 : 1;
        double motors[2] = {0, 0};
        for (int i = 0; i < axes; ++i) motors[i] = sign(i) * s.position[i] / wiring_.axis[i].steps_per_mm();
        if (wiring_.wall.on) {
            const gcode::WallPlotter wall(wiring_.wall.left, wiring_.wall.right, wiring_.wall.segment);
            const gcode::real cords[2] = {gcode::real(motors[0]), gcode::real(motors[1])};
            gcode::real at[2];
            wall.from_motors(cords, at, 2);
            xy[0] = at[0], xy[1] = at[1];
        } else {
            xy[0] = motors[0], xy[1] = motors[1];
        }
    }
    const gcode::Parser* p = runner_.streaming() ? runner_.parser() : nullptr;
    const double feed = p && p->feed() > 0 ? p->feed() * 60 : 0;
    const double z = wiring_.pen.pin >= 0 && !pen_down_ ? 5 : 0;  // the pen: up is Z5
    // Bf: moves the runner can still take, and bytes of input free (of kRxBuffer, as $I says).
    const uint32_t input = fifo_free() > kRxReserve ? fifo_free() - kRxReserve : 0;
    out("<%s|MPos:%.3f,%.3f,%.3f|Bf:%lu,%lu|FS:%.0f,0|WCO:%.3f,%.3f,0.000>\r\n", state, xy[0], xy[1], z,
        (unsigned long)runner_.room(), (unsigned long)input, feed, p ? p->offset(0) : 0.0,
        p && wiring_.xy() ? p->offset(1) : 0.0);
}
