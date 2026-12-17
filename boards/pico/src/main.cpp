// USB serial control: one text command per line in, one JSON object per line out.
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "config.hpp"
#include "gcode_runner.hpp"
#include "machine.hpp"
#include "saved_config.hpp"
#include "hardware/clocks.h"
#include "hardware/flash.h"
#include "pico/bootrom.h"
#include "pico/flash.h"
#include "pico/stdlib.h"
#include "pio_batch_stepper.hpp"
#include "xy_stepper.hpp"

namespace {
XyStepper xy;  // X/Y mode, when active: every motion command goes to it
Machine wiring = [] {  // what is loaded: the saved config (cfg), or what `axes` sent
    Machine m;
    m.axis[0] = machine::default_a4988();
    return m;
}();

// Commands and replies use the machine's directions: `rev` flips an axis's motor.
int sign(int axis) { return wiring.axis[axis].rev ? -1 : 1; }
MotionParams params;
double corner_speed = 400;  // X/Y joined moves: through a 90 degree corner
uint32_t queue_us = 20000;
uint32_t cores = 1;  // for joined moves
double joined_weight = 1;  // X/Y: the Y weight from join begin, for the config's caps

const char* result_name(MoveResult r) {
    switch (r) {
        case MoveResult::None: return "none";
        case MoveResult::Complete: return "complete";
        case MoveResult::Stopped: return "stopped";
        case MoveResult::Aborted: return "aborted";
        case MoveResult::Underrun: return "underrun";
        case MoveResult::CountMismatch: return "count_mismatch";
        case MoveResult::HostTimeout: return "host_timeout";
    }
    return "unknown";
}

uint32_t runner_room();  // G-code on the board: room in its queue

void print_status(PioBatchStepper& motor, const char* type) {
    const StepperStatus s = motor.status();
    const auto b = [](bool v) { return v ? "true" : "false"; };
    printf("{\"type\":\"%s\",\"moving\":%s,\"enabled\":%s,\"dry\":%s,\"position\":%lld,"
           "\"position_certain\":%s,\"planned_speed\":%.1f,\"planned_steps\":%lu,"
           "\"emitted_steps\":%lu,\"planned_us\":%llu,\"elapsed_us\":%llu,"
           "\"queued_packets\":%lu,\"planned_packets\":%lu,\"late_steps\":%lu,\"joined\":%s,"
           "\"free_moves\":%lu,\"segments\":%lu,\"dir_pin\":%d,\"cores\":%lu,\"result\":\"%s\","
           "\"coils\":%lu,\"gcode_room\":%lu}\n",
           type, b(s.moving), b(s.enabled), b(s.dry_run), sign(0) * s.position, b(s.position_certain),
           s.planned_speed, (unsigned long)s.planned_steps, (unsigned long)s.emitted_steps,
           s.planned_us, s.elapsed_us, (unsigned long)s.queued_packets,
           (unsigned long)s.planned_packets, (unsigned long)s.late_steps, b(s.joined),
           (unsigned long)s.free_moves, (unsigned long)s.segments, s.dir_pin ? 1 : 0,
           (unsigned long)s.cores, result_name(s.result), (unsigned long)s.coils, (unsigned long)runner_room());
}

// The same fields as print_status where they mean the same: position is X's.
void print_xy_status(const char* type) {
    const XyStatus s = xy.status();
    const auto b = [](bool v) { return v ? "true" : "false"; };
    printf("{\"type\":\"%s\",\"axes\":\"xy\",\"moving\":%s,\"enabled\":%s,\"dry\":%s,"
           "\"position\":%lld,\"position_y\":%lld,\"position_certain\":%s,\"planned_speed\":0,"
           "\"elapsed_us\":%llu,\"queued_packets\":0,\"late_steps\":%lu,\"joined\":%s,"
           "\"free_moves\":%lu,\"segments\":%lu,\"result\":\"%s\",\"coils\":%lu,"
           "\"coils_y\":%lu,\"gcode_room\":%lu}\n",
           type, b(s.moving), b(s.enabled), b(s.dry_run), sign(0) * s.position[XyStepper::kX],
           sign(1) * s.position[XyStepper::kY], b(s.position_certain), s.elapsed_us,
           (unsigned long)s.late_steps, b(s.joined), (unsigned long)s.free_moves,
           (unsigned long)s.segments, result_name(s.result), (unsigned long)s.coils[0],
           (unsigned long)s.coils[1], (unsigned long)runner_room());
}

void print_params(PioBatchStepper&) {
    const AxisConfig& x = wiring.axis[0];
    const char* name = xy.active() ? "none" : x.type == AxisType::Uln2003 ? "uln2003" : "a4988";
    char axes[machine::kMaxFormatted];
    machine::format(wiring, axes, sizeof axes);
    printf("{\"type\":\"params\",\"speed\":%.3f,\"accel\":%.3f,\"start\":%.3f,"
           "\"batch_us\":%lu,\"queue_us\":%lu,\"a2\":%d,\"limit_us\":%.3f,"
           "\"cores\":%lu,\"batch_steps\":%lu,\"driver\":\"%s\",\"coils\":\"%s\","
           "\"axes\":\"%s\",\"corner\":%.3f,\"machine\":\"%s\",\"board\":\"pico2\"}\n",
           params.speed, params.accel, params.start_speed,
           (unsigned long)params.batch_us, (unsigned long)queue_us,
           params.merged ? 1 : 0, params.limit_us, (unsigned long)cores,
           (unsigned long)params.max_batch_steps, name, x.half ? "half" : "full",
           xy.active() ? "xy" : "one", corner_speed, axes);
}

void reply(const char* error) {
    if (error) printf("{\"type\":\"error\",\"message\":\"%s\"}\n", error);
    else printf("{\"type\":\"ok\"}\n");
}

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

const char* set_param(const char* name, const char* text) {
    double v;
    if (!name || !parse_number(text, v)) return "usage: set <name> <number>";
    const auto in = [&](double lo, double hi) { return v >= lo && v <= hi; };
    if (!strcmp(name, "speed")) {
        if (!in(1, 150000)) return "speed range is 1..150000";
        params.speed = v;
    } else if (!strcmp(name, "accel")) {
        if (!in(1, 2000000)) return "accel range is 1..2000000";
        params.accel = v;
    } else if (!strcmp(name, "start")) {
        if (!in(1, 5000)) return "start range is 1..5000";
        params.start_speed = v;
    } else if (!strcmp(name, "batch_us")) {
        if (!in(500, 100000)) return "batch_us range is 500..100000";
        params.batch_us = static_cast<uint32_t>(v);
    } else if (!strcmp(name, "queue_us")) {
        if (!in(5000, 100000)) return "queue_us range is 5000..100000";
        queue_us = static_cast<uint32_t>(v);
    } else if (!strcmp(name, "a2")) {  // 0 = normal batches, 1 = A2 packing
        if (v != 0 && v != 1) return "a2 is 0 or 1";
        params.merged = v == 1;
    } else if (!strcmp(name, "limit_us")) {  // A2 only
        if (!in(1, 25)) return "limit_us range is 1..25";
        params.limit_us = v;
    } else if (!strcmp(name, "cores")) {  // joined moves only
        if (v != 1 && v != 2) return "cores is 1 or 2";
        cores = static_cast<uint32_t>(v);
    } else if (!strcmp(name, "corner")) {  // X/Y joined moves, in weighted microsteps/s
        if (!in(0, 150000)) return "corner range is 0..150000";
        corner_speed = v;
    } else if (!strcmp(name, "batch_steps")) {  // benchmark only: moves then need dry on
        if (!in(0, 1000000)) return "batch_steps range is 0..1000000 (0 = off)";
        params.max_batch_steps = static_cast<uint32_t>(v);
    } else {
        return "names: speed accel start batch_us queue_us a2 limit_us cores corner batch_steps";
    }
    return nullptr;
}

// Joined moves use the accel, limit_us, queue_us and cores settings.
//   join begin [ACCEL] | join end | j STEPS SPEED [STEPS SPEED ...]
// X/Y mode: join begin [ACCEL [Y_WEIGHT]] | join end | j DX DY SPEED [DX DY SPEED ...]
// Y_WEIGHT: X microsteps per Y microstep of travel. ACCEL and SPEED are along the path,
// in X microsteps.
void handle_xy_joined(bool moves) {
    const char* error = nullptr;
    if (moves) {
        XyStepper::Move list[8];
        uint32_t count = 0;
        while (const char* dx = strtok(nullptr, " \t")) {
            double speed;
            if (count == 8 || !parse_steps(dx, list[count].d[0]) ||
                !parse_steps(strtok(nullptr, " \t"), list[count].d[1]) ||
                !parse_number(strtok(nullptr, " \t"), speed) || speed < 1 || speed > 1000000) {
                reply("usage: j DX DY SPEED [DX DY SPEED ...] (up to 8), speed 1..1000000");
                return;
            }
            // Never over the config's max_velocity (as G-code), whoever sends the move.
            speed = wiring.cap_speed(list[count].d[0], list[count].d[1], speed, joined_weight);
            list[count].d[0] *= sign(0);
            list[count].d[1] *= sign(1);
            list[count++].speed = speed;
        }
        error = count ? xy.add_joined(list, count) : "no moves";
    } else {
        const char* action = strtok(nullptr, " \t");
        if (action && !strcmp(action, "begin")) {
            double accel = params.accel, weight = 1;
            const char* a = strtok(nullptr, " \t");
            const char* w = strtok(nullptr, " \t");
            if (a && (!parse_number(a, accel) || accel < 1 || accel > 2000000)) {
                error = "accel range is 1..2000000";
            } else if (w && (!parse_number(w, weight) || weight < 0.001 || weight > 1000)) {
                error = "Y weight range is 0.001..1000";
            } else {
                joined_weight = weight;
                accel = wiring.cap_accel(accel, weight);  // never over the config's max_accel
                error = xy.begin_joined(accel, corner_speed, weight, params.limit_us, queue_us);
            }
        } else if (action && !strcmp(action, "end")) {
            error = xy.end_joined();
        } else {
            error = "usage: join begin [ACCEL [Y_WEIGHT]] | join end";
        }
    }
    if (error) reply(error);
    else printf("{\"type\":\"joined\",\"free_moves\":%lu}\n", (unsigned long)xy.status().free_moves);
}

// Unloads what is loaded and loads m: X/Y mode if it has a Y driver, otherwise one motor.
// Driver off and not moving.
const char* apply(PioBatchStepper& motor, const Machine& m) {
    if (m.pen.pin >= 0) return "the Pico has no pen servo yet: use the ESP32, or leave out [pen]";
    if (xy.active()) {
        if (const char* error = xy.end()) return error;
    } else {
        const StepperStatus s = motor.status();
        if (s.moving) return "moving";
        if (s.enabled) return "disable the driver first";
    }
    const char* error = m.xy() ? motor.set_driver(AxisConfig{}) : motor.set_driver(m.axis[0]);
    if (!error && m.xy()) error = xy.start(m);
    if (!error) wiring = m;
    return error;
}

// axes [x DRIVER ... [y DRIVER ...]]: what each axis is wired to (machine.hpp).
void handle_axes(PioBatchStepper& motor) {
    const char* words[machine::kMaxWords];
    int count = 0;
    while (const char* word = strtok(nullptr, " \t")) {
        if (count == machine::kMaxWords) {
            reply("too many words");
            return;
        }
        words[count++] = word;
    }
    const char* error = nullptr;
    if (count) {
        Machine m;
        error = machine::parse(words, count, m);
        if (!error) error = apply(motor, m);
    }
    if (error) reply(error);
    else print_params(motor);
}

// ---- the config saved in flash (saved_config.hpp) ----

// The last sector of flash. Flashing new firmware leaves it alone.
constexpr uint32_t kConfigOffset = PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE;
saved_config::Upload upload;
uint8_t sector[saved_config::kRecordSize];  // what to write

const uint8_t* saved_record() { return reinterpret_cast<const uint8_t*>(XIP_BASE + kConfigOffset); }

bool stopped_and_off(PioBatchStepper& motor) {
    if (xy.active()) {
        const XyStatus s = xy.status();
        return !s.moving && !s.enabled;
    }
    const StepperStatus s = motor.status();
    return !s.moving && !s.enabled;
}

bool erase_only = false;

// Runs with the other core paused and interrupts off: flash can't be read meanwhile.
void write_sector(void*) {
    flash_range_erase(kConfigOffset, FLASH_SECTOR_SIZE);
    if (!erase_only) flash_range_program(kConfigOffset, sector, FLASH_SECTOR_SIZE);
}

// Writes `sector`, or only erases. A write takes about 50 ms, so only while stopped.
const char* write_flash(PioBatchStepper& motor, bool erase) {
    if (!stopped_and_off(motor)) return "stop and disable the driver first";
    erase_only = erase;
    return flash_safe_execute(write_sector, nullptr, 1000) == PICO_OK ? nullptr : "flash write failed";
}

void put_char(char c) { putchar_raw(c); }

void print_saved() {
    saved_config::Saved saved;
    if (!saved_config::decode(saved_record(), saved)) {
        printf("{\"type\":\"cfg\",\"saved\":false}\n");
        return;
    }
    printf("{\"type\":\"cfg\",\"saved\":true,\"axes\":\"%s\",\"text\":\"", saved.axes);
    saved_config::json_escape(saved.text, saved.text_length, put_char);
    printf("\"}\n");
}

// cfg | cfg begin | cfg + LINE | cfg save AXES WORDS ... | cfg clear
//   cfg save applies the words, as `axes` does, then saves them with the lines sent since
//   cfg begin. The Pico applies the saved words when it starts. cfg clear forgets them.
//   cfg + LINE is handled in handle(), before the line is split into words.
void handle_cfg(PioBatchStepper& motor) {
    const char* action = strtok(nullptr, " \t");
    if (!action || !strcmp(action, "get")) {
        print_saved();
        return;
    }
    if (!strcmp(action, "begin")) {
        upload.begin();
        reply(nullptr);
        return;
    }
    if (!strcmp(action, "clear")) {
        reply(write_flash(motor, true));
        return;
    }
    if (strcmp(action, "save")) {
        reply("usage: cfg | cfg begin | cfg + LINE | cfg save AXES WORDS ... | cfg clear");
        return;
    }
    const char* words[machine::kMaxWords];
    int count = 0;
    while (const char* word = strtok(nullptr, " \t")) {
        if (count == machine::kMaxWords) {
            reply("too many words");
            return;
        }
        words[count++] = word;
    }
    Machine m;
    const char* error = upload.started() ? nullptr : "send cfg begin and the lines first";
    if (!error) error = machine::parse(words, count, m);
    char axes[machine::kMaxFormatted];
    if (!error) {
        machine::format(m, axes, sizeof axes);
        error = saved_config::encode(axes, upload.text(), upload.length(), sector);
    }
    if (!error) error = apply(motor, m);  // also checks it is stopped with the driver off
    if (!error) error = write_flash(motor, false);
    upload.clear();
    if (error) reply(error);
    else print_params(motor);
}

// At startup: the saved wiring, if there is one.
void load_saved(PioBatchStepper& motor) {
    saved_config::Saved saved;
    if (!saved_config::decode(saved_record(), saved)) return;
    char words_text[saved_config::kMaxAxes + 1];
    strcpy(words_text, saved.axes);
    const char* words[machine::kMaxWords];
    int count = 0;
    for (char* word = strtok(words_text, " "); word && count < machine::kMaxWords; word = strtok(nullptr, " ")) {
        words[count++] = word;
    }
    Machine m;
    if (!machine::parse(words, count, m)) apply(motor, m);
}

// ---- G-code on the board (motion/gcode_runner.hpp) ----

// The runner's view of this board's joined moves: one motor, or X/Y mode.
struct PicoJoined : JoinedOutput {
    PioBatchStepper* motor = nullptr;
    const char* begin(double accel, double corner, double y_weight) override {
        if (xy.active()) return xy.begin_joined(accel, corner, y_weight, params.limit_us, queue_us);
        return motor->begin_joined(accel, params.limit_us, queue_us, cores == 2);
    }
    const char* add(const gcode::Move* m, uint32_t count) override {
        if (xy.active()) {
            XyStepper::Move list[8];
            for (uint32_t i = 0; i < count; ++i) {
                list[i] = {{sign(0) * m[i].steps[0], sign(1) * m[i].steps[1]}, m[i].speed};
            }
            return xy.add_joined(list, count);
        }
        PioBatchStepper::JoinedMove list[16];
        for (uint32_t i = 0; i < count; ++i) list[i] = {sign(0) * m[i].steps[0], m[i].speed};
        return motor->add_joined(list, count);
    }
    const char* end() override { return xy.active() ? xy.end_joined() : motor->end_joined(); }
    uint32_t free_moves() override {
        return xy.active() ? xy.status().free_moves : motor->status().free_moves;
    }
    uint32_t max_batch() override { return xy.active() ? 8 : 16; }
    bool moving() override { return xy.active() ? xy.status().moving : motor->status().moving; }
    int64_t position(int axis) override {
        if (xy.active()) return sign(axis) * xy.status().position[axis];
        return axis ? 0 : sign(0) * motor->status().position;
    }
    uint64_t now_us() override { return time_us_64(); }
};
GcodeRunner runner;
PicoJoined joined_output;
uint32_t runner_room() { return runner.room(); }

void reply_room(const char* error) {
    if (!error) printf("{\"type\":\"gcode\",\"room\":%lu}\n", (unsigned long)runner.room());
    else if (!strcmp(error, "busy")) printf("{\"type\":\"busy\",\"room\":%lu}\n", (unsigned long)runner.room());
    else reply(error);
}

// gcode begin [xonly] | gcode end. Lines come with `g LINE` (handled in handle()).
void handle_gcode(PioBatchStepper& motor) {
    const char* action = strtok(nullptr, " \t");
    const char* option = strtok(nullptr, " \t");
    if (action && !strcmp(action, "begin") && (!option || !strcmp(option, "xonly"))) {
        const bool ready = xy.active() ? xy.status().enabled || xy.status().dry_run
                                       : motor.status().enabled || motor.status().dry_run;
        joined_output.motor = &motor;
        reply_room(ready ? runner.begin(wiring, gcode::Limits{}, joined_output, option != nullptr)
                         : "driver disabled: send enable, or dry on");
    } else if (action && !strcmp(action, "end") && !option) {
        runner.end();
        reply_room(nullptr);
    } else {
        reply("usage: gcode begin [xonly] | gcode end, and g LINE for each line");
    }
}

void print_gcode_finished() {
    const bool done = runner.state() == GcodeRunner::State::Done;
    printf("{\"type\":\"gcode_done\",\"result\":\"%s\",\"lines\":%lu,\"message\":\"%s\"}\n",
           done ? "complete" : "failed", (unsigned long)runner.lines(), done ? "" : runner.error());
}

// Shortcuts for the default wiring: A4988 on GP2-GP4, ULN2003 on GP6-GP9.
//   driver a4988 | driver uln2003 half|full: one motor
//   xy on half|full: X on the ULN2003, Y on the A4988. xy off: the A4988 alone
void handle_shortcut(PioBatchStepper& motor, const char* cmd, const char* a, const char* b) {
    const bool driver = !strcmp(cmd, "driver");
    const bool mode = b && (!strcmp(b, "half") || !strcmp(b, "full"));
    Machine m;
    const char* error = driver ? "usage: driver a4988 | driver uln2003 half|full"
                               : "usage: xy on half|full | xy off";
    if (driver && a && !strcmp(a, "a4988") && !b) {
        m.axis[0] = machine::default_a4988();
        error = nullptr;
    } else if (driver && a && !strcmp(a, "uln2003") && mode) {
        m.axis[0] = machine::default_uln2003(!strcmp(b, "half"));
        error = nullptr;
    } else if (!driver && a && !strcmp(a, "on") && mode) {
        m.axis[0] = machine::default_uln2003(!strcmp(b, "half"));
        m.axis[1] = machine::default_a4988();
        error = nullptr;
    } else if (!driver && a && !strcmp(a, "off") && !b) {
        m.axis[0] = machine::default_a4988();
        error = nullptr;
    }
    if (!error) error = apply(motor, m);
    if (error) reply(error);
    else print_params(motor);
}

// X/Y mode: the commands that make sense with two motors.
void handle_xy_mode(const char* cmd, const char* a) {
    const auto is = [&](const char* name) { return !strcmp(cmd, name); };
    if (is("status")) {
        print_xy_status("status");
    } else if (is("enable")) {
        reply(xy.enable());
    } else if (is("disable")) {
        reply(xy.disable());
    } else if (is("dry")) {
        if (a && !strcmp(a, "on")) reply(xy.set_dry_run(true));
        else if (a && !strcmp(a, "off")) reply(xy.set_dry_run(false));
        else reply("usage: dry on|off");
    } else if (is("stop")) {
        xy.stop();
        reply(nullptr);
    } else if (is("abort")) {
        xy.abort();
        reply(nullptr);
    } else if (is("zero")) {
        reply(xy.zero());
    } else if (is("bootsel")) {
        const char* error = xy.disable();
        reply(error);
        if (!error) {
            stdio_flush();
            sleep_ms(100);
            reset_usb_boot(0, 0);
        }
    } else if (is("help")) {
        printf("{\"type\":\"help\",\"commands\":\"X/Y mode: status | params | set NAME VALUE | "
               "enable | disable | dry on/off | axes ... | cfg ... | gcode begin/end | g LINE | xy on half/full | xy off | join begin [ACCEL [Y_WEIGHT]] | "
               "join end | j DX DY SPEED ... | stop | abort | zero | bootsel\"}\n");
    } else {
        reply("not in X/Y mode: send xy off first");
    }
}

void handle_joined(PioBatchStepper& motor, bool moves) {
    if (xy.active()) {
        handle_xy_joined(moves);
        return;
    }
    const char* error = nullptr;
    if (moves) {
        PioBatchStepper::JoinedMove list[16];
        uint32_t count = 0;
        while (const char* steps = strtok(nullptr, " \t")) {
            double speed;
            if (count == 16 || !parse_steps(steps, list[count].steps) ||
                !parse_number(strtok(nullptr, " \t"), speed) || speed < 1 || speed > 150000) {
                reply("usage: j STEPS SPEED [STEPS SPEED ...], speed 1..150000");
                return;
            }
            list[count].speed = wiring.cap_speed(list[count].steps, 0, speed);  // the config's max
            list[count++].steps *= sign(0);
        }
        error = count ? motor.add_joined(list, count) : "no moves";
    } else {
        const char* action = strtok(nullptr, " \t");
        if (action && !strcmp(action, "begin")) {
            double accel = params.accel;  // can be given here, without changing the setting
            const char* text = strtok(nullptr, " \t");
            if (text && (!parse_number(text, accel) || accel < 1 || accel > 2000000)) {
                error = "accel range is 1..2000000";
            } else {
                error = motor.begin_joined(wiring.cap_accel(accel), params.limit_us, queue_us, cores == 2);
            }
        } else if (action && !strcmp(action, "end")) {
            error = motor.end_joined();
        } else {
            error = "usage: join begin [ACCEL] | join end";
        }
    }
    if (error) reply(error);
    else printf("{\"type\":\"joined\",\"free_moves\":%lu}\n", (unsigned long)motor.status().free_moves);
}

void handle(PioBatchStepper& motor, char* line) {
    // cfg + LINE: the rest of the line exactly as sent, spaces and all.
    if (!strncmp(line, "cfg +", 5) && (line[5] == 0 || line[5] == ' ')) {
        reply(upload.add_line(line[5] ? line + 6 : line + 5));
        return;
    }
    // g LINE: one line of G-code, exactly as sent.
    if (line[0] == 'g' && (line[1] == ' ' || line[1] == 0)) {
        reply_room(runner.line(line[1] ? line + 2 : line + 1));
        return;
    }
    const char* cmd = strtok(line, " \t");
    if (!cmd) return;
    if (!strcmp(cmd, "cfg")) {
        handle_cfg(motor);
        return;
    }
    if (!strcmp(cmd, "gcode")) {
        handle_gcode(motor);
        return;
    }
    // Stop and Abort end a G-code program too. Then the planner stops as usual.
    if (!strcmp(cmd, "stop") || !strcmp(cmd, "abort")) runner.cancel();
    if (!strcmp(cmd, "j") || !strcmp(cmd, "join")) {
        handle_joined(motor, cmd[1] == 0);
        return;
    }
    if (!strcmp(cmd, "axes")) {
        handle_axes(motor);
        return;
    }
    const char* a = strtok(nullptr, " \t");
    const char* b = strtok(nullptr, " \t");
    const char* c = strtok(nullptr, " \t");
    const auto is = [&](const char* name) { return !strcmp(cmd, name); };

    if (is("xy") || is("driver")) {
        handle_shortcut(motor, cmd, a, b);
    } else if (is("params")) {
        print_params(motor);
    } else if (is("set")) {
        const char* error = set_param(a, b);
        if (error) reply(error);
        else print_params(motor);
    } else if (xy.active()) {
        handle_xy_mode(cmd, a);
    } else if (is("status")) {
        print_status(motor, "status");
    } else if (is("params")) {
        print_params(motor);
    } else if (is("set")) {
        const char* error = set_param(a, b);
        if (error) reply(error);
        else print_params(motor);
    } else if (is("enable")) {
        reply(motor.enable());
    } else if (is("disable")) {
        reply(motor.disable());
    } else if (is("dry")) {
        if (a && !strcmp(a, "on")) reply(motor.set_dry_run(true));
        else if (a && !strcmp(a, "off")) reply(motor.set_dry_run(false));
        else reply("usage: dry on|off");
    } else if (is("move") || is("move_const")) {
        int32_t steps;
        if (!parse_steps(a, steps)) {
            reply("usage: move|move_const <microsteps>, up to +/-1000000000");
            return;
        }
        MotionParams p = params;
        // Never over the config's max_velocity and max_accel (as G-code).
        p.speed = wiring.cap_speed(steps, 0, p.speed);
        p.accel = is("move_const") ? 0 : wiring.cap_accel(p.accel);
        p.start_speed = std::fmin(p.start_speed, p.speed);
        reply(motor.move(sign(0) * steps, p, queue_us));
    } else if (is("bench")) {
        // Constant rate through the whole pipeline, one step every PERIOD cycles.
        double period;
        int32_t steps;
        BenchPulse pulse;
        pulse.fast_pad = c && !strcmp(c, "fastpad");
        pulse.fast = pulse.fast_pad || (c && !strcmp(c, "fast"));
        if ((c && !pulse.fast) || !parse_number(a, period) || period < 3 || period > 100000 ||
            period != std::floor(period) || !parse_steps(b, steps) || steps <= 0) {
            reply("usage: bench <period in cycles, 5..100000> <steps> [fast|fastpad], minimum 3 if fast");
            return;
        }
        MotionParams p = params;
        p.accel = 0;
        p.speed = clock_get_hz(clk_sys) / period;
        pulse.period = static_cast<uint32_t>(period);
        reply(motor.move(sign(0) * steps, p, queue_us, pulse));
    } else if (is("spin")) {
        double iterations;
        SpinResult r;
        const bool timer_off = b && !strcmp(b, "idle");
        if (!parse_number(a, iterations) || iterations < 1 || iterations > 500e6 ||
            (b && !timer_off)) {
            reply("usage: spin <iterations, up to 500000000> [idle]");
            return;
        }
        const char* error = motor.spin(static_cast<uint32_t>(iterations), timer_off, r);
        if (error) {
            reply(error);
            return;
        }
        printf("{\"type\":\"spin\",\"iterations\":%.0f,\"elapsed_us\":%llu,"
               "\"moving_start\":%s,\"moving_end\":%s}\n",
               std::floor(iterations), r.elapsed_us, r.moving_start ? "true" : "false",
               r.moving_end ? "true" : "false");
    } else if (is("profile")) {
        const Profile p = motor.profile();
        const auto print = [](const char* name, const CycleStat& s) {
            printf(",\"%s\":{\"count\":%lu,\"total\":%llu,\"max\":%lu}", name,
                   (unsigned long)s.count, s.total, (unsigned long)s.max);
        };
        printf("{\"type\":\"profile\"");
        print("tick", p.tick);
        print("plan", p.plan);
        print("dma", p.dma);
        print("feed", p.feed);
        printf(",\"waits\":%lu}\n", (unsigned long)p.waits);
    } else if (is("stop")) {
        motor.stop();
        reply(nullptr);
    } else if (is("abort")) {
        motor.abort();
        reply(nullptr);
    } else if (is("zero")) {
        reply(motor.zero());
    } else if (is("bootsel")) {
        // Rebooting releases EN, so only allow it with the driver off.
        const char* error = motor.disable();
        reply(error);
        if (!error) {
            stdio_flush();
            sleep_ms(100);
            reset_usb_boot(0, 0);
        }
    } else if (is("help")) {
        printf("{\"type\":\"help\",\"commands\":\"status | params | set NAME VALUE | enable | "
               "disable | dry on/off | axes ... | cfg ... | gcode begin/end | g LINE | driver a4988 | driver uln2003 half/full | xy on half/full | move N | move_const N | join begin/end | j STEPS SPEED ... | bench PERIOD STEPS [fast/fastpad] | spin N [idle] | profile | stop | abort | zero | bootsel\"}\n");
    } else {
        reply("unknown command: try help");
    }
}
}  // namespace

int main() {
    PioBatchStepper::init_pins_safe();
    stdio_init_all();
    static PioBatchStepper motor;
    motor.init();
    xy.init();
    load_saved(motor);

    char line[256];
    size_t length = 0;
    bool overflow = false;
    uint64_t last_command = 0;
    while (true) {
        const int c = getchar_timeout_us(1000);
        if (c == '\n' || c == '\r') {
            line[length] = 0;
            last_command = time_us_64();
            if (overflow) {
                upload.clear();  // it may have been a config line
                reply("line too long");
            }
            else handle(motor, line);
            last_command = time_us_64();  // spin can take a while
            length = 0;
            overflow = false;
        } else if (c >= 0) {
            if (length < sizeof(line) - 1) line[length++] = static_cast<char>(c);
            else overflow = true;
        }
        // The PC sends the moves, and the user needs it for Stop.
        if (time_us_64() - last_command > config::kHostTimeoutUs) {
            if (runner.active()) runner.cancel();
            if (motor.joined_active()) motor.stop(MoveResult::HostTimeout);
            if (xy.joined_active()) xy.stop(MoveResult::HostTimeout);
        }
        runner.poll();
        if (runner.take_finished()) print_gcode_finished();
        if (motor.take_finished()) print_status(motor, "finished");
        if (xy.take_finished()) print_xy_status("finished");
    }
}
