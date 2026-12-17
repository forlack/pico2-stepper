#include "controller.hpp"

#include "protocol.hpp"

#include <cerrno>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {
Platform* printing_to = nullptr;  // for json_escape's callback

void put_char(char c) { printing_to->write(&c, 1); }

const char* b(bool v) { return v ? "true" : "false"; }

bool parse_number(const char* text, double& out) {
    if (!text) return false;
    char* end;
    out = strtod(text, &end);
    return end != text && *end == 0 && std::isfinite(out);
}

bool parse_steps(const char* text, int32_t& out) {
    if (!text) return false;
    char* end;
    errno = 0;
    const long long v = strtoll(text, &end, 10);
    if (errno || end == text || *end || v < -1000000000LL || v > 1000000000LL) return false;
    out = static_cast<int32_t>(v);
    return true;
}
}  // namespace

void Controller::out(const char* format, ...) {
    char text[640];
    va_list args;
    va_start(args, format);
    const int n = vsnprintf(text, sizeof text, format, args);
    va_end(args);
    if (n > 0) p_.write(text, static_cast<size_t>(n) < sizeof text ? n : sizeof text - 1);
}

void Controller::reply(const char* error) {
    if (error) out("{\"type\":\"error\",\"message\":\"%s\"}\n", error);
    else out("{\"type\":\"ok\"}\n");
}

void Controller::reply_room(const char* error) {
    if (!error) out("{\"type\":\"gcode\",\"room\":%lu}\n", (unsigned long)runner_.room());
    else if (!strcmp(error, "busy")) out("{\"type\":\"busy\",\"room\":%lu}\n", (unsigned long)runner_.room());
    else reply(error);
}

// ---- Startup ----

void Controller::start() {
    joined_.c = this;
    saved_config::Saved saved;
    if (p_.load_record(record_) && saved_config::decode(record_, saved)) {
        char text[saved_config::kMaxAxes + 1];
        snprintf(text, sizeof text, "%s", saved.axes);
        const char* words[machine::kMaxWords];
        int count = 0;
        for (char* w = strtok(text, " "); w && count < machine::kMaxWords; w = strtok(nullptr, " ")) {
            words[count++] = w;
        }
        Machine m;
        if (!machine::parse(words, count, m)) apply(m);
    }
    last_command_ = p_.now_us();
    out("{\"type\":\"hello\",\"protocol\":\"%s\",\"board\":\"%s\"}\n", proto::kVersion, p_.name());
}

const char* Controller::apply(const Machine& m) {
    const TimerStatus s = stepper_.status();
    if (s.moving) return "moving";
    if (s.enabled) return "disable the driver first";
    // The servo before the steppers: stopping one resets its pin, which the new config may
    // give to a motor. A board with no servo output refuses a pen and changes nothing.
    const int old_pin = has_machine_ ? wiring_.pen.pin : -1;
    const bool moved = old_pin != m.pen.pin;
    if (moved && m.pen.pin >= 0 && !p_.servo_start(m.pen.pin)) return "this board can't drive a pen servo";
    if (moved && old_pin >= 0) p_.servo_stop(old_pin);
    if (const char* error = stepper_.start(m)) {
        if (moved && m.pen.pin >= 0) p_.servo_stop(m.pen.pin);
        if (moved && old_pin >= 0 && p_.servo_start(old_pin)) p_.servo_write(old_pin, pen_us_);
        return error;
    }
    wiring_ = m;
    has_machine_ = true;
    pen_down_ = false;
    pen_us_ = 0;
    set_pen(false);  // a new config starts with the pen up
    return nullptr;
}

void Controller::set_pen(bool down) {
    if (wiring_.pen.pin < 0) return;
    pen_down_ = down;
    pen_us_ = static_cast<uint32_t>(down ? wiring_.pen.down_us : wiring_.pen.up_us);
    p_.servo_write(wiring_.pen.pin, pen_us_);
}

const char* Controller::pen_name() const {
    if (!has_machine_ || wiring_.pen.pin < 0) return "none";
    if (pen_us_ == static_cast<uint32_t>(wiring_.pen.up_us) && !pen_down_) return "up";
    if (pen_us_ == static_cast<uint32_t>(wiring_.pen.down_us) && pen_down_) return "down";
    return "other";  // a pulse width set by hand
}

// pen up | pen down | pen US (a pulse width, to find the up and down positions)
void Controller::handle_pen(const char* what) {
    if (!has_machine_ || wiring_.pen.pin < 0) return reply("no pen: add [pen] to the config");
    if (runner_.active()) return reply("a G-code program is running");
    double us;
    if (what && !strcmp(what, "up")) {
        set_pen(false);
    } else if (what && !strcmp(what, "down")) {
        set_pen(true);
    } else if (parse_number(what, us) && us >= machine::kMinPulseUs && us <= machine::kMaxPulseUs) {
        pen_us_ = static_cast<uint32_t>(us);
        pen_down_ = false;
        p_.servo_write(wiring_.pen.pin, pen_us_);
    } else {
        return reply("usage: pen up | pen down | pen US (a pulse width, 400 to 2600)");
    }
    out("{\"type\":\"pen\",\"pen\":\"%s\",\"us\":%lu}\n", pen_name(), (unsigned long)pen_us_);
}

// ---- The main loop ----

void Controller::feed_char(unsigned char c) {
    if (bin_rx_state_ != 0) return bin_byte(c);
    if (!length_ && !overflow_ && c == proto::kMagic0) {
        bin_rx_hdr_[0] = proto::kMagic0;
        bin_rx_state_ = 1;
        return;
    }
    if (!length_ && !overflow_ && c == proto::kCancelByte) {
        bin_reset();
        runner_.cancel();
        if (stepper_.joined_active()) stepper_.stop();
        set_pen(false);
        raw_join_ = false;
        run_kind_ = RunKind::None;
        out("{\"type\":\"stopped\"}\n");
        return;
    }
    if (c == '\n' || c == '\r') {
        line_[length_] = 0;
        last_command_ = p_.now_us();
        if (overflow_) {
            upload_.clear();
            reply("line too long");
        } else if (length_) {
            handle(line_);
        }
        last_command_ = p_.now_us();
        length_ = 0;
        overflow_ = false;
    } else if (length_ < sizeof line_ - 1) {
        line_[length_++] = static_cast<char>(c);
    } else {
        overflow_ = true;
    }
}

void Controller::poll() {
    for (int c; !bin_full() && (c = p_.read_char()) >= 0;) {
        feed_char(static_cast<unsigned char>(c));
    }
    if (bin_head_ != bin_tail_) bin_drain();
    // Legacy PC-streamed `join` moves rely on host polling; C1 streams, G-code and jogs don't.
    if (raw_join_ && !runner_.active() && p_.now_us() - last_command_ > kHostTimeoutUs && stepper_.joined_active()) {
        stepper_.stop(StepResult::HostTimeout);
        set_pen(false);
        raw_join_ = false;
    }
    stepper_.poll();
    const bool finished = stepper_finished();
    runner_.poll();
    if (runner_.take_finished()) {
        const bool done = runner_.state() == GcodeRunner::State::Done;
        const RunKind kind = run_kind_;
        run_kind_ = RunKind::None;
        if (kind == RunKind::Stream) {
            out("{\"type\":\"stream_done\",\"result\":\"%s\",\"ops\":%lu,\"seq\":%u,\"message\":\"%s\"}\n",
                done ? "complete" : "failed", (unsigned long)runner_.lines(), static_cast<unsigned>(stream_seq_),
                done ? "" : runner_.error());
        } else if (kind == RunKind::Gcode) {
            out("{\"type\":\"gcode_done\",\"result\":\"%s\",\"lines\":%lu,\"message\":\"%s\"}\n",
                done ? "complete" : "failed", (unsigned long)runner_.lines(), done ? "" : runner_.error());
        }
    }
    if (finished) {
        raw_join_ = false;
        print_status("finished");
    }
    poll_telemetry();
}

// Once when joined moves end. Before the runner's poll: if the steps ran out, the moves
// weren't all made, and the runner must not carry on as if they were.
bool Controller::stepper_finished() {
    if (!stepper_.take_finished()) return false;
    if (stepper_.status().result == StepResult::Underrun) {
        runner_.stop_with("the motors ran out of steps (underrun)");
    }
    return true;
}

// ---- Reports ----

void Controller::print_status(const char* type) {
    const TimerStatus s = stepper_.status();
    double xy[2] = {0, 0}, cords[2] = {0, 0};
    current_xy(s, xy, cords);
    const char* st = state_name(s);
    if (wiring_.xy()) {
        out("{\"type\":\"%s\",\"state\":\"%s\",\"held\":%s,\"axes\":\"xy\",\"moving\":%s,\"enabled\":%s,\"dry\":%s,"
            "\"position\":%lld,\"position_y\":%lld,\"position_certain\":%s,\"xy\":[%.3f,%.3f],\"cords\":[%.3f,%.3f],"
            "\"planned_speed\":0,\"elapsed_us\":%llu,\"queued_packets\":0,\"late_steps\":%lu,\"joined\":%s,"
            "\"free_moves\":%lu,\"segments\":%lu,\"result\":\"%s\",\"coils\":%lu,\"coils_y\":%lu,"
            "\"gcode_room\":%lu,\"stream_seq\":%u,\"pen\":\"%s\",\"pen_us\":%lu}\n",
            type, st, b(runner_.held()), b(s.moving), b(s.enabled), b(s.dry_run),
            (long long)(sign(0) * s.position[0]), (long long)(sign(1) * s.position[1]), b(s.position_certain),
            xy[0], xy[1], cords[0], cords[1], (unsigned long long)s.elapsed_us, (unsigned long)s.late_steps,
            b(s.moving), (unsigned long)s.free_moves, (unsigned long)s.segments, step_result_name(s.result),
            (unsigned long)s.coils[0], (unsigned long)s.coils[1], (unsigned long)runner_.room(),
            static_cast<unsigned>(stream_seq_), pen_name(), (unsigned long)pen_us_);
        return;
    }
    out("{\"type\":\"%s\",\"state\":\"%s\",\"held\":%s,\"moving\":%s,\"enabled\":%s,\"dry\":%s,\"position\":%lld,"
        "\"position_certain\":%s,\"xy\":[%.3f,0],\"planned_speed\":%.1f,\"planned_steps\":%llu,"
        "\"emitted_steps\":%lu,\"planned_us\":0,\"elapsed_us\":%llu,"
        "\"queued_packets\":0,\"planned_packets\":0,\"late_steps\":%lu,\"joined\":%s,"
        "\"free_moves\":%lu,\"segments\":%lu,\"dir_pin\":0,\"cores\":1,\"result\":\"%s\","
        "\"coils\":%lu,\"gcode_room\":%lu,\"stream_seq\":%u,\"pen\":\"%s\",\"pen_us\":%lu}\n",
        type, st, b(runner_.held()), b(s.moving), b(s.enabled), b(s.dry_run), (long long)(sign(0) * s.position[0]),
        b(s.position_certain), xy[0], s.moving ? speed_ : 0.0,
        (unsigned long long)(planned_steps_ ? planned_steps_ : s.steps[0]), (unsigned long)s.steps[0],
        (unsigned long long)s.elapsed_us, (unsigned long)s.late_steps, b(s.moving),
        (unsigned long)s.free_moves, (unsigned long)s.segments, step_result_name(s.result),
        (unsigned long)s.coils[0], (unsigned long)runner_.room(), static_cast<unsigned>(stream_seq_), pen_name(),
        (unsigned long)pen_us_);
}

void Controller::print_params() {
    char axes[machine::kMaxFormatted] = "";
    if (has_machine_) machine::format(wiring_, axes, sizeof axes);
    const AxisConfig& x = wiring_.axis[0];
    const char* driver = !has_machine_ || wiring_.xy() ? "none" : x.type == AxisType::Uln2003 ? "uln2003" : "a4988";
    out("{\"type\":\"params\",\"speed\":%.3f,\"accel\":%.3f,\"start\":%.3f,"
        "\"batch_us\":2000,\"queue_us\":%lu,\"commit_us\":%lu,\"a2\":1,\"limit_us\":%.3f,"
        "\"cores\":1,\"batch_steps\":0,\"driver\":\"%s\",\"coils\":\"%s\","
        "\"axes\":\"%s\",\"corner\":%.3f,\"machine\":\"%s\",\"board\":\"%s\"}\n",
        speed_, accel_, start_, (unsigned long)queue_us_, (unsigned long)stepper_.commit_us(), limit_us_, driver, x.half ? "half" : "full",
        wiring_.xy() ? "xy" : "one", corner_, axes, p_.name());
}

void Controller::print_saved() {
    saved_config::Saved saved;
    if (!p_.load_record(record_) || !saved_config::decode(record_, saved)) {
        out("{\"type\":\"cfg\",\"saved\":false}\n");
        return;
    }
    out("{\"type\":\"cfg\",\"saved\":true,\"axes\":\"%s\",\"text\":\"", saved.axes);
    printing_to = &p_;
    saved_config::json_escape(saved.text, saved.text_length, put_char);
    out("\"}\n");
}

// ---- Commands ----

const char* Controller::set_param(const char* name, const char* text) {
    double v;
    if (!name || !parse_number(text, v)) return "usage: set <name> <number>";
    const auto in = [&](double lo, double hi) { return v >= lo && v <= hi; };
    if (!strcmp(name, "speed")) {
        if (!in(1, limits_.max_speed)) return "speed is too high for this board";
        speed_ = v;
    } else if (!strcmp(name, "accel")) {
        if (!in(1, 2000000)) return "accel range is 1..2000000";
        accel_ = v;
    } else if (!strcmp(name, "start")) {
        if (!in(1, 5000)) return "start range is 1..5000";
        start_ = v;
    } else if (!strcmp(name, "queue_us")) {
        if (!in(5000, 100000)) return "queue_us range is 5000..100000";
        queue_us_ = static_cast<uint32_t>(v);
    } else if (!strcmp(name, "commit_us")) {
        if (!in(5000, 200000)) return "commit_us range is 5000..200000";
        stepper_.set_commit_us(static_cast<uint32_t>(v));
    } else if (!strcmp(name, "limit_us")) {
        if (!in(1, 25)) return "limit_us range is 1..25";
        limit_us_ = v;
    } else if (!strcmp(name, "corner")) {
        if (!in(0, 150000)) return "corner range is 0..150000";
        corner_ = v;
    } else if (!strcmp(name, "a2") || !strcmp(name, "cores") || !strcmp(name, "batch_us")) {
        // The Pico's choices: this board always packs as A2 on one core.
    } else {
        return "names: speed accel start queue_us commit_us limit_us corner";
    }
    return nullptr;
}

void Controller::handle_axes() {
    const char* words[machine::kMaxWords];
    int count = 0;
    while (const char* word = strtok(nullptr, " \t")) {
        if (count == machine::kMaxWords) return reply("too many words");
        words[count++] = word;
    }
    const char* error = nullptr;
    if (count) {
        Machine m;
        error = machine::parse(words, count, m);
        if (!error) error = apply(m);
    }
    if (error) reply(error);
    else print_params();
}

void Controller::handle_cfg() {
    const char* action = strtok(nullptr, " \t");
    if (!action || !strcmp(action, "get")) return print_saved();
    if (!strcmp(action, "begin")) {
        upload_.begin();
        return reply(nullptr);
    }
    if (!strcmp(action, "clear")) {
        const TimerStatus s = stepper_.status();
        if (s.moving || s.enabled) return reply("stop and disable the driver first");
        return reply(p_.erase_record() ? nullptr : "storage write failed");
    }
    if (strcmp(action, "save")) return reply("usage: cfg | cfg begin | cfg + LINE | cfg save AXES WORDS ... | cfg clear");
    const char* words[machine::kMaxWords];
    int count = 0;
    while (const char* word = strtok(nullptr, " \t")) {
        if (count == machine::kMaxWords) return reply("too many words");
        words[count++] = word;
    }
    Machine m;
    const char* error = upload_.started() ? nullptr : "send cfg begin and the lines first";
    if (!error) error = machine::parse(words, count, m);
    char axes[machine::kMaxFormatted];
    if (!error) {
        machine::format(m, axes, sizeof axes);
        error = saved_config::encode(axes, upload_.text(), upload_.length(), record_);
    }
    if (!error) error = apply(m);  // also checks it is stopped with the driver off
    if (!error && !p_.save_record(record_)) error = "storage write failed";
    upload_.clear();
    if (error) reply(error);
    else print_params();
}

// One motor: a joined move of one, with this acceleration, at the speed setting.
const char* Controller::single_move(int32_t steps, double accel) {
    if (wiring_.xy()) return "not in X/Y mode: use joined moves";
    if (!steps) return nullptr;
    // Never over the config's max_velocity and max_accel (as G-code).
    const double speed = wiring_.cap_speed(steps, 0, speed_);
    if (const char* error = stepper_.begin_joined(wiring_.cap_accel(accel), corner_, 1, limit_us_, queue_us_)) {
        return error;
    }
    const TimerStepper::Move m{{sign(0) * steps, 0}, speed};
    if (const char* error = stepper_.add_joined(&m, 1)) {
        stepper_.abort();
        return error;
    }
    planned_steps_ = steps < 0 ? -static_cast<int64_t>(steps) : steps;
    return stepper_.end_joined();
}

// join begin [ACCEL [Y_WEIGHT]] | join end | j STEPS SPEED ... | j DX DY SPEED ...
void Controller::handle_joined(bool moves) {
    const char* error = nullptr;
    const bool xy = wiring_.xy();
    if (moves) {
        TimerStepper::Move list[16];
        uint32_t count = 0;
        while (const char* first = strtok(nullptr, " \t")) {
            double speed;
            int32_t dy = 0;
            if (count == (xy ? 8u : 16u) || !parse_steps(first, list[count].d[0]) ||
                (xy && !parse_steps(strtok(nullptr, " \t"), dy)) ||
                !parse_number(strtok(nullptr, " \t"), speed) || speed < 1 || speed > 1000000) {
                return reply(xy ? "usage: j DX DY SPEED [DX DY SPEED ...] (up to 8), speed 1..1000000"
                                : "usage: j STEPS SPEED [STEPS SPEED ...], speed 1..150000");
            }
            // Never over the config's max_velocity (as G-code), whoever sends the move.
            list[count].speed = wiring_.cap_speed(list[count].d[0], dy, speed, joined_weight_);
            list[count].d[0] *= sign(0);
            list[count++].d[1] = sign(1) * dy;
        }
        error = count ? stepper_.add_joined(list, count) : "no moves";
    } else {
        const char* action = strtok(nullptr, " \t");
        if (action && !strcmp(action, "begin")) {
            double accel = accel_, weight = 1;
            const char* a = strtok(nullptr, " \t");
            const char* w = strtok(nullptr, " \t");
            if (a && (!parse_number(a, accel) || accel < 1 || accel > 2000000)) {
                error = "accel range is 1..2000000";
            } else if (w && (!parse_number(w, weight) || weight < 0.001 || weight > 1000)) {
                error = "Y weight range is 0.001..1000";
            } else {
                planned_steps_ = 0;
                joined_weight_ = weight;
                error = stepper_.begin_joined(wiring_.cap_accel(accel, weight), corner_, weight, limit_us_,
                                              queue_us_);
                if (!error) raw_join_ = true;
            }
        } else if (action && !strcmp(action, "end")) {
            error = stepper_.end_joined();
        } else {
            error = "usage: join begin [ACCEL [Y_WEIGHT]] | join end";
        }
    }
    if (error) reply(error);
    else out("{\"type\":\"joined\",\"free_moves\":%lu}\n", (unsigned long)stepper_.free_moves());
}

void Controller::handle_gcode() {
    const char* action = strtok(nullptr, " \t");
    const char* option = strtok(nullptr, " \t");
    if (action && !strcmp(action, "begin") && (!option || !strcmp(option, "xonly"))) {
        const TimerStatus s = stepper_.status();
        if (!s.enabled && !s.dry_run) return reply("driver disabled: send enable, or dry on");
        planned_steps_ = 0;
        runner_.set_history(&history_);
        const char* err = runner_.begin(wiring_, limits_, joined_, option != nullptr);
        if (!err) run_kind_ = RunKind::Gcode;
        reply_room(err);
    } else if (action && !strcmp(action, "end") && !option) {
        runner_.end();
        reply_room(nullptr);
    } else {
        reply("usage: gcode begin [xonly] | gcode end, and g LINE for each line");
    }
}

void Controller::handle(char* line) {
    // Lines taken exactly as sent: a config line, a line of G-code, or WiFi credentials.
    if (!strncmp(line, "cfg +", 5) && (line[5] == 0 || line[5] == ' ')) {
        return reply(upload_.add_line(line[5] ? line + 6 : line + 5));
    }
    if (line[0] == 'g' && (line[1] == ' ' || line[1] == 0)) {
        return reply_room(runner_.line(line[1] ? line + 2 : line + 1));
    }
    if (!strncmp(line, "wifi", 4) && (line[4] == 0 || line[4] == ' ' || line[4] == '\t')) {
        const char* rest = line + 4;
        while (*rest == ' ' || *rest == '\t') ++rest;
        return handle_wifi(rest);
    }
    const char* cmd = strtok(line, " \t");
    if (!cmd) return;
    const auto is = [&](const char* name) { return !strcmp(cmd, name); };
    if (is("j") || is("join")) return handle_joined(cmd[1] == 0);
    if (is("axes")) return handle_axes();
    if (is("cfg")) return handle_cfg();
    if (is("gcode")) return handle_gcode();
    if (is("stream")) return handle_stream();
    if (is("hold")) return handle_hold();
    if (is("resume")) return handle_resume();
    if (is("cord")) return handle_cord();
    if (is("jog")) return handle_jog();
    if (is("telemetry")) return handle_telemetry();
    if (is("perf")) return handle_perf();
    if (is("pen")) return handle_pen(strtok(nullptr, " \t"));
    const char* a = strtok(nullptr, " \t");
    const char* b2 = strtok(nullptr, " \t");
    if (is("hello")) {
        out("{\"type\":\"hello\",\"protocol\":\"%s\",\"board\":\"%s\"}\n", proto::kVersion, p_.name());
    } else if (is("status")) {
        print_status("status");
    } else if (is("params")) {
        print_params();
    } else if (is("set")) {
        const char* error = set_param(a, b2);
        if (error) reply(error);
        else print_params();
    } else if (!has_machine_ && !is("help")) {
        reply("no machine: send axes, or save a config from the dashboard");
    } else if (is("enable")) {
        reply(stepper_.enable());
    } else if (is("disable")) {
        reply(stepper_.disable());
    } else if (is("dry")) {
        if (a && !strcmp(a, "on")) reply(stepper_.set_dry_run(true));
        else if (a && !strcmp(a, "off")) reply(stepper_.set_dry_run(false));
        else reply("usage: dry on|off");
    } else if (is("move") || is("move_const")) {
        int32_t steps;
        if (!parse_steps(a, steps)) return reply("usage: move|move_const <microsteps>, up to +/-1000000000");
        reply(single_move(steps, is("move_const") ? 2000000 : accel_));
    } else if (is("stop")) {
        bin_reset();
        runner_.cancel();
        stepper_.stop();
        set_pen(false);
        raw_join_ = false;
        reply(nullptr);
    } else if (is("abort")) {
        bin_reset();
        runner_.cancel();
        stepper_.abort();
        set_pen(false);
        raw_join_ = false;
        reply(nullptr);
    } else if (is("zero")) {
        if (runner_.active() || stepper_.status().moving) return reply("busy: stop before zeroing");
        reply(stepper_.zero());
    } else if (is("help")) {
        out("{\"type\":\"help\",\"protocol\":\"%s\",\"commands\":\"hello | status | params | set NAME VALUE | "
            "enable | disable | dry on/off | axes ... | cfg ... | stream begin/end | gcode begin/end | g LINE | "
            "hold | resume | jog X Y SPEED [abs] | cord L R SPEED | pen up/down/US | telemetry HZ | "
            "wifi [ssid|password|rejoin|stats|reset] | perf | move N | join begin/end | j ... | stop | abort | zero\"}\n",
            proto::kVersion);
    } else if (is("driver") || is("xy") || is("bench") || is("spin") || is("profile") || is("bootsel")) {
        reply("not on this board: use axes, or a config from the dashboard");
    } else {
        reply("unknown command: try help");
    }
}

// ---- The runner's view of the joined moves ----

const char* Controller::Joined::begin(double accel, double corner, double y_weight) {
    return c->stepper_.begin_joined(accel, corner, y_weight, c->limit_us_, c->queue_us_);
}

const char* Controller::Joined::add(const gcode::Move* m, uint32_t count) {
    TimerStepper::Move list[16];
    for (uint32_t i = 0; i < count; ++i) {
        list[i] = {{c->sign(0) * m[i].steps[0], c->wiring_.xy() ? c->sign(1) * m[i].steps[1] : 0}, m[i].speed};
    }
    return c->stepper_.add_joined(list, count);
}

const char* Controller::Joined::end() { return c->stepper_.end_joined(); }
uint32_t Controller::Joined::free_moves() { return c->stepper_.free_moves(); }
uint32_t Controller::Joined::max_batch() { return c->wiring_.xy() ? 8 : 16; }
bool Controller::Joined::moving() { return c->stepper_.status().moving; }
int64_t Controller::Joined::position(int axis) { return c->sign(axis) * c->stepper_.status().position[axis]; }
uint64_t Controller::Joined::now_us() { return c->p_.now_us(); }

const char* Controller::Joined::pen(bool down, double& wait_seconds) {
    if (c->wiring_.pen.pin < 0) return "the config has no pen";
    wait_seconds = 0;
    if (c->stepper_.status().dry_run) return nullptr;  // a test run: the pen stays where it is
    // The servo needs no time if it's already there.
    const bool moves = down != c->pen_down_ || std::strcmp(c->pen_name(), down ? "down" : "up");
    c->set_pen(down);
    if (moves) wait_seconds = c->wiring_.pen.wait_ms / 1000;
    return nullptr;
}

bool Controller::Joined::pen_down() { return c->pen_down_; }
bool Controller::Joined::resting() { return c->stepper_.resting(); }

void Controller::Joined::keep_fed() {
    const uint64_t start = c->p_.now_us();
    c->stepper_.poll();
    c->fed_us_ += c->p_.now_us() - start;
}

void Controller::Joined::steps_made(uint64_t counts[2]) {
    const TimerStatus s = c->stepper_.status();
    counts[0] = s.steps[0];
    counts[1] = s.steps[1];
}
