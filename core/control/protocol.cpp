// Motion Protocol v1 handlers in Controller: C1 binary Cartesian streaming, credit ACKs,
// feed hold/resume, Cartesian jog, raw per-cord jog, push telemetry, perf and WiFi JSON.
#include "protocol.hpp"

#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "controller.hpp"
#include "wall_plotter.hpp"

namespace {
bool parse_double(const char* text, double& out) {
    if (!text) return false;
    char* end;
    out = strtod(text, &end);
    return end != text && *end == 0 && std::isfinite(out);
}
}  // namespace

// ---- C1 Binary Cartesian framing ----

void Controller::bin_reset() {
    bin_head_ = bin_tail_ = 0;
    bin_rx_state_ = 0;
    bin_rx_pos_ = 0;
}

void Controller::bin_byte(unsigned char c) {
    if (bin_rx_state_ == 1) {
        if (c == proto::kMagic1) {
            bin_rx_hdr_[1] = proto::kMagic1;
            bin_rx_pos_ = 2;
            bin_rx_state_ = 2;
            return;
        }
        bin_rx_state_ = 0;
        feed_char(c);
        return;
    }
    if (bin_rx_state_ == 2) {
        bin_rx_hdr_[bin_rx_pos_++] = c;
        if (bin_rx_pos_ < 8) return;
        const uint16_t seq = static_cast<uint16_t>(bin_rx_hdr_[4] | (bin_rx_hdr_[5] << 8));
        const uint16_t len = static_cast<uint16_t>(bin_rx_hdr_[6] | (bin_rx_hdr_[7] << 8));
        if (len > kBinMaxPayload) {
            out("{\"type\":\"ack\",\"seq\":%u,\"error\":\"payload too large\"}\n", seq);
            bin_rx_state_ = 0;
            return;
        }
        BinFrame& f = bin_queue_[bin_tail_ % kBinSlots];
        f.kind = bin_rx_hdr_[2];
        f.flags = bin_rx_hdr_[3];
        f.seq = seq;
        f.len = len;
        f.offset = 0;
        bin_rx_pos_ = 0;
        bin_rx_state_ = len ? 3 : 4;
        return;
    }
    if (bin_rx_state_ == 3) {
        BinFrame& f = bin_queue_[bin_tail_ % kBinSlots];
        f.data[bin_rx_pos_++] = c;
        if (bin_rx_pos_ == f.len) {
            bin_rx_pos_ = 0;
            bin_rx_state_ = 4;
        }
        return;
    }
    if (bin_rx_state_ == 4) {
        bin_rx_crc_[bin_rx_pos_++] = c;
        if (bin_rx_pos_ < 4) return;
        bin_rx_state_ = 0;
        const uint32_t want = static_cast<uint32_t>(bin_rx_crc_[0]) |
                              (static_cast<uint32_t>(bin_rx_crc_[1]) << 8) |
                              (static_cast<uint32_t>(bin_rx_crc_[2]) << 16) |
                              (static_cast<uint32_t>(bin_rx_crc_[3]) << 24);
        BinFrame& f = bin_queue_[bin_tail_ % kBinSlots];
        const uint64_t t0 = p_.now_us();
        uint32_t got = proto::crc32_update(0, bin_rx_hdr_ + 2, 6);
        got = proto::crc32_update(got, f.data, f.len);
        perf_parse_us_ += p_.now_us() - t0;
        if (got != want) {
            out("{\"type\":\"ack\",\"seq\":%u,\"error\":\"crc mismatch\"}\n", f.seq);
            return;
        }
        ++bin_tail_;
    }
}

const char* Controller::ensure_stream() {
    if (!has_machine_ || !wiring_.has_motion()) return "no machine config: save one first";
    const TimerStatus st = stepper_.status();
    if (!st.enabled && !st.dry_run) return "driver disabled: send enable, or dry on";
    if (runner_.active() && run_kind_ == RunKind::Stream) return nullptr;
    if (runner_.active()) return "another program is running";
    if (st.moving) return "busy";
    runner_.set_history(&history_);
    const char* err = runner_.begin(wiring_, limits_, joined_, false, nullptr, false);
    if (!err) {
        run_kind_ = RunKind::Stream;
        stream_seq_ = 0;
    }
    return err;
}

void Controller::bin_drain() {
    const uint64_t budget_start = p_.now_us();
    while (bin_head_ != bin_tail_ && p_.now_us() - budget_start < kLineBudgetUs) {
        BinFrame& f = bin_queue_[bin_head_ % kBinSlots];
        if (const char* err = ensure_stream()) {
            if (!strcmp(err, "busy")) return;
            out("{\"type\":\"ack\",\"seq\":%u,\"error\":\"%s\"}\n", f.seq, err);
            ++bin_head_;
            continue;
        }
        bool failed = false;
        while (f.offset < f.len && p_.now_us() - budget_start < kLineBudgetUs) {
            const uint64_t t0 = p_.now_us(), fed = fed_us_;
            const char* err = nullptr;
            uint16_t next_off = f.offset;
            if (f.kind == proto::kKindCartesian) {
                if (static_cast<size_t>(f.len - f.offset) < sizeof(BinCartesianOp)) {
                    err = "truncated cartesian op";
                } else {
                    BinCartesianOp op;
                    memcpy(&op, f.data + f.offset, sizeof op);
                    next_off = static_cast<uint16_t>(f.offset + sizeof op);
                    err = runner_.binary_cartesian(op);
                }
            } else {
                err = "unsupported binary frame kind";
            }
            if (err && !strcmp(err, "busy")) return;  // try again next poll
            const uint64_t took = p_.now_us() - t0 - (fed_us_ - fed);
            perf_parse_us_ += took;
            if (took > perf_line_max_us_) perf_line_max_us_ = took;
            ++perf_lines_;
            if (err) {
                out("{\"type\":\"ack\",\"seq\":%u,\"error\":\"%s\"}\n", f.seq, err);
                ++bin_head_;
                failed = true;
                break;
            }
            f.offset = next_off;
        }
        if (!failed && f.offset >= f.len) {
            stream_seq_ = f.seq;
            if (f.flags & proto::kFlagEnd) runner_.end();
            out("{\"type\":\"ack\",\"seq\":%u,\"room\":%lu,\"ops\":%lu}\n", f.seq,
                (unsigned long)runner_.room(), (unsigned long)runner_.lines());
            ++bin_head_;
        }
    }
}

// ---- Motion Protocol v1 JSON commands ----

void Controller::handle_stream() {
    const char* action = strtok(nullptr, " \t");
    if (action && !strcmp(action, "begin")) {
        if (const char* err = ensure_stream()) return reply(err);
        out("{\"type\":\"stream\",\"room\":%lu}\n", (unsigned long)runner_.room());
    } else if (action && !strcmp(action, "end")) {
        if (runner_.active() && run_kind_ == RunKind::Stream) runner_.end();
        out("{\"type\":\"stream\",\"room\":%lu}\n", (unsigned long)runner_.room());
    } else {
        reply("usage: stream begin | stream end");
    }
}

void Controller::handle_hold() {
    if (!runner_.active()) return reply("nothing is running");
    if (runner_.held()) return reply("already held");
    if (runner_.hold()) stepper_.stop();
    reply(nullptr);
}

void Controller::handle_resume() {
    if (!runner_.active() || !runner_.held()) return reply("not held");
    runner_.resume();
    reply(nullptr);
}

// Raw per-cord / per-motor jog in mm: `cord L_MM R_MM SPEED_MM_S` (or `cord L_MM SPEED_MM_S` on 1-axis).
// Bypasses Cartesian kinematics so you can wind/slacken each spool independently during setup.
void Controller::handle_cord() {
    if (!has_machine_ || !wiring_.has_motion()) return reply("no machine config: save one first");
    const TimerStatus s = stepper_.status();
    if (s.moving || runner_.active()) return reply("busy: machine is moving");
    if (!s.enabled && !s.dry_run) return reply("driver disabled: send enable, or dry on");
    double l_mm = 0, r_mm = 0, speed_mm_s = 0;
    const char* a = strtok(nullptr, " \t");
    const char* b = strtok(nullptr, " \t");
    const char* c = strtok(nullptr, " \t");
    if (wiring_.xy()) {
        if (!parse_double(a, l_mm) || !parse_double(b, r_mm) || !parse_double(c, speed_mm_s) || speed_mm_s <= 0) {
            return reply("usage: cord LEFT_MM RIGHT_MM SPEED_MM_S");
        }
    } else {
        if (!parse_double(a, l_mm) || !parse_double(b, speed_mm_s) || speed_mm_s <= 0) {
            return reply("usage: cord MM SPEED_MM_S");
        }
    }
    const double spm0 = wiring_.axis[0].steps_per_mm();
    const double spm1 = wiring_.xy() ? wiring_.axis[1].steps_per_mm() : spm0;
    const int32_t dx = static_cast<int32_t>(std::nearbyint(l_mm * spm0));
    const int32_t dy = wiring_.xy() ? static_cast<int32_t>(std::nearbyint(r_mm * spm1)) : 0;
    if (!dx && !dy) return reply(nullptr);
    const double weight = wiring_.xy() ? spm0 / spm1 : 1.0;
    const double accel = wiring_.cap_accel(wiring_.accel() * spm0, weight);
    const double corner = wiring_.corner * spm0;
    const double speed = wiring_.cap_speed(dx, dy, speed_mm_s * spm0, weight);
    if (const char* err = stepper_.begin_joined(accel, corner, weight, limit_us_, queue_us_)) return reply(err);
    const TimerStepper::Move m{{sign(0) * dx, wiring_.xy() ? sign(1) * dy : 0}, speed};
    if (const char* err = stepper_.add_joined(&m, 1)) {
        stepper_.abort();
        return reply(err);
    }
    raw_join_ = false;
    reply(stepper_.end_joined());
}

// Cartesian X/Y jog through active kinematics: `jog X_MM Y_MM SPEED_MM_S [abs]` (relative by default).
void Controller::handle_jog() {
    if (!has_machine_ || !wiring_.has_motion()) return reply("no machine config: save one first");
    const TimerStatus s = stepper_.status();
    if (s.moving || runner_.active()) return reply("busy: machine is moving");
    if (!s.enabled && !s.dry_run) return reply("driver disabled: send enable, or dry on");
    double x = 0, y = 0, speed_mm_s = 0;
    const char* a = strtok(nullptr, " \t");
    const char* b = strtok(nullptr, " \t");
    const char* c = strtok(nullptr, " \t");
    const char* mode = strtok(nullptr, " \t");
    if (!parse_double(a, x) || !parse_double(b, y) || !parse_double(c, speed_mm_s) || speed_mm_s <= 0) {
        return reply("usage: jog X_MM Y_MM SPEED_MM_S [abs]");
    }
    const bool absolute = mode && !strcmp(mode, "abs");
    if (mode && !absolute && strcmp(mode, "rel")) return reply("usage: jog X_MM Y_MM SPEED_MM_S [abs|rel]");
    double cur_xy[2] = {0, 0}, cords[2] = {0, 0};
    current_xy(s, cur_xy, cords);
    const double tx = absolute ? x : cur_xy[0] + x;
    const double ty = absolute ? y : cur_xy[1] + y;
    runner_.set_history(&history_);
    if (const char* err = runner_.begin(wiring_, limits_, joined_, false, nullptr, false)) return reply(err);
    BinCartesianOp op{};
    op.op = 1;
    op.flags = 1;
    op.x = static_cast<float>(tx);
    op.y = static_cast<float>(ty);
    op.feed = static_cast<float>(speed_mm_s * 60.0);
    if (const char* err = runner_.binary_cartesian(op)) {
        runner_.reset();
        return reply(err);
    }
    run_kind_ = RunKind::Jog;
    runner_.end();
    reply(nullptr);
}

void Controller::handle_telemetry() {
    const char* a = strtok(nullptr, " \t");
    double hz = 0;
    if (!parse_double(a, hz) || hz < 0 || hz > 20) return reply("usage: telemetry <0..20>");
    telemetry_hz_ = static_cast<uint8_t>(std::nearbyint(hz));
    last_telemetry_us_ = 0;
    out("{\"type\":\"telemetry\",\"hz\":%u}\n", static_cast<unsigned>(telemetry_hz_));
}

void Controller::handle_perf() {
    const TimerStepper::Perf s = stepper_.take_perf();
    const uint32_t pieces = runner_.pushed() - perf_pushed_;
    uint64_t moves_hash, steps_hash;
    runner_.take_fingerprints(moves_hash, steps_hash);
    out("{\"type\":\"perf\",\"lines\":%lu,\"pieces\":%lu,\"parse_us\":%llu,\"line_max_us\":%llu,"
        "\"lead_min_us\":%lld,\"gap_max_us\":%llu,\"underruns\":%lu,"
        "\"moves_hash\":\"%016llx\",\"steps_hash\":\"%016llx\"}\n",
        (unsigned long)perf_lines_, (unsigned long)pieces, (unsigned long long)perf_parse_us_,
        (unsigned long long)perf_line_max_us_, (long long)s.lead_min_us, (unsigned long long)s.gap_max_us,
        (unsigned long)s.underruns, (unsigned long long)moves_hash, (unsigned long long)steps_hash);
    perf_parse_us_ = perf_line_max_us_ = 0;
    perf_lines_ = 0;
    perf_pushed_ = runner_.pushed();
}

void Controller::handle_wifi(const char* args) {
    char buf[384] = "";
    if (!p_.wifi_cmd(args ? args : "", buf, sizeof buf)) {
        out("{\"type\":\"wifi\",\"supported\":false}\n");
        return;
    }
    out("%s\n", buf);
}

void Controller::current_xy(const TimerStatus& s, double xy[2], double cords[2]) const {
    xy[0] = xy[1] = cords[0] = cords[1] = 0;
    if (!has_machine_ || !wiring_.has_motion()) return;
    const int axes = wiring_.xy() ? 2 : 1;
    for (int i = 0; i < axes; ++i) cords[i] = sign(i) * s.position[i] / wiring_.axis[i].steps_per_mm();
    if (wiring_.wall.on) {
        const gcode::WallPlotter wall(wiring_.wall.left, wiring_.wall.right, wiring_.wall.segment);
        const gcode::real m[2] = {gcode::real(cords[0]), gcode::real(cords[1])};
        gcode::real at[2];
        wall.from_motors(m, at, 2);
        xy[0] = at[0];
        xy[1] = at[1];
    } else {
        xy[0] = cords[0];
        xy[1] = cords[1];
    }
}

const char* Controller::state_name(const TimerStatus& s) const {
    if (!has_machine_ || !wiring_.has_motion()) return "alarm";
    if (runner_.held()) return "hold";
    if (s.moving || (runner_.active() && !runner_.idle())) return "run";
    return "idle";
}

void Controller::poll_telemetry() {
    if (!telemetry_hz_) return;
    const TimerStatus s = stepper_.status();
    const char* st = state_name(s);
    const uint64_t now = p_.now_us();
    const bool active = !strcmp(st, "run") || !strcmp(st, "hold");
    const uint64_t period = active ? (1000000ull / telemetry_hz_) : 1000000ull;
    if (st != last_state_ || now - last_telemetry_us_ >= period) {
        last_state_ = st;
        last_telemetry_us_ = now;
        print_status("telemetry_status");
    }
}
