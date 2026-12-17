#include "gcode_runner.hpp"

#include <cstdio>
#include <new>

namespace {
uint64_t magnitude(int64_t v) { return static_cast<uint64_t>(v < 0 ? -v : v); }
}  // namespace

const char* GcodeRunner::begin(const Machine& m, const gcode::Limits& limits, JoinedOutput& out,
                               bool x_only, const gcode::Kinematics* kinematics, bool stream) {
    if (active()) return "a G-code program is already running";
    if (!m.has_motion()) return "the config has no steps, mm and limits: save it from the dashboard";
    if (out.moving()) return "moving";
    gcode::Settings s;
    s.axes = m.xy() ? 2 : 1;
    for (int i = 0; i < s.axes; ++i) {
        s.steps_per_mm[i] = m.axis[i].steps_per_mm();
        s.max_speed[i] = m.axis_velocity(i);
        s.start_steps[i] = out.position(i);
    }
    s.path_speed = m.max_velocity;
    s.x_only = x_only;
    s.limits = limits;
    if (!kinematics && m.wall.on) {
        if (x_only) return "X only can't be used with a wall plotter";
        wall_ = gcode::WallPlotter(m.wall.left, m.wall.right, m.wall.segment);
        kinematics = &wall_;
    }
    s.kinematics = kinematics;
    s.max_segments = kMaxSegments;
    s.pen = m.pen.pin >= 0;
    s.pen_down = s.pen && out.pen_down();
    const double per_mm = s.steps_per_mm[0];
    accel_ = m.accel() * per_mm;
    corner_ = m.corner * per_mm;
    weight_ = s.axes == 2 ? per_mm / s.steps_per_mm[1] : 1;
    settings_ = s;
    if (parser_) parser_->~Parser();
    parser_ = new (parser_space_) gcode::Parser(s, *this);
    out_ = &out;
    head_ = tail_ = lines_ = 0;
    h_head_ = h_sent_ = h_tail_ = 0;
    stream_ = stream;
    ending_ = joined_ = overflow_ = finished_ = waiting_ = false;
    held_ = resume_ = stopping_ = reposition_ = jogging_ = false;
    pause_until_ = 0;
    error_ = nullptr;
    state_ = State::Running;
    return nullptr;
}

void GcodeRunner::restart_parser() {
    gcode::Settings s = settings_;
    for (int i = 0; i < s.axes; ++i) s.start_steps[i] = parser_->planned()[i];
    s.pen_down = parser_->pen_down();
    parser_->~Parser();
    parser_ = new (parser_space_) gcode::Parser(s, *this);
}

const char* GcodeRunner::line(const char* text) {
    if (!active() || ending_) return "no G-code program is running: send gcode begin";
    if (room() < kLineRoom) return "busy";
    ++lines_;
    const gcode::Status status = parser_->line(text);
    if (overflow_) {
        fail("a line made too many moves");
        return error_;
    }
    if (status == gcode::Status::Error) return parser_->message();
    if (status == gcode::Status::End) {
        if (stream_) restart_parser();  // Grbl: M2 resets the modes, and the stream goes on
        else end();
    }
    return nullptr;
}

const char* GcodeRunner::binary_cartesian(const BinCartesianOp& op) {
    if (!active() || ending_) return "no stream is running: send stream begin";
    if (room() < kLineRoom) return "busy";
    ++lines_;
    gcode::Status status = gcode::Status::Ok;
    if (op.op == 1 || op.op == 2) {
        status = parser_->move_xy(op.op == 2, op.x, op.y, (op.flags & 1) != 0, op.feed);
    } else if (op.op == 3) {
        parser_->command_pen(op.x != 0.0f);
    } else if (op.op == 4) {
        status = parser_->command_pause(op.x);
    } else if (op.op == 5) {
        parser_->set_origin(op.x, op.y);
    } else if (op.op == 6) {
        end();
    } else {
        return "unknown binary cartesian op";
    }
    if (overflow_) {
        fail("a move made too many segments");
        return error_;
    }
    if (status == gcode::Status::Error) return parser_->message();
    return nullptr;
}

const char* GcodeRunner::jog(const char* text) {
    if (!streaming()) return "not streaming";
    if (!idle()) return "not idle";
    // Grbl's rule: every jog gives its own feed, so a jog never borrows the program's.
    bool feed = false;
    for (const char* c = text; *c && *c != ';' && *c != '('; ++c) feed |= *c == 'F' || *c == 'f';
    if (!feed) return "a jog needs an F (mm/min)";
    char line[gcode::Parser::kMaxLine + 8];
    snprintf(line, sizeof line, "G1 %s", text);
    gcode::Parser jog(*parser_);  // a copy: its modes are thrown away afterwards
    const gcode::Status status = jog.line(line);
    if (overflow_) {
        fail("a line made too many moves");
        return error_;
    }
    if (status == gcode::Status::Error) {
        head_ = tail_;  // a jog runs whole or not at all
        snprintf(jog_error_, sizeof jog_error_, "%s", jog.message());  // jog goes out of scope
        return jog_error_;
    }
    if (status == gcode::Status::End) return "a jog can't end the program";
    parser_->set_position(jog.planned(), jog.pen_down());
    jogging_ = head_ != tail_;
    return nullptr;
}

void GcodeRunner::end() {
    if (active() && !stream_) ending_ = true;
}

void GcodeRunner::cancel() {
    if (!active()) return;
    head_ = tail_;
    state_ = State::Failed;
    error_ = "stopped";
    finished_ = true;
    joined_ = false;  // the caller stops the planner, which ends the joined moves
}

void GcodeRunner::reset() {
    head_ = tail_;
    h_head_ = h_sent_ = h_tail_ = 0;
    state_ = State::Idle;
    joined_ = waiting_ = held_ = resume_ = stopping_ = reposition_ = jogging_ = finished_ = false;
}

void GcodeRunner::fail(const char* error) {
    error_ = error;
    head_ = tail_;
    if (joined_) out_->end();
    joined_ = false;
    state_ = State::Failed;
    finished_ = true;
}

bool GcodeRunner::take_finished() {
    const bool was = finished_;
    finished_ = false;
    return was;
}

bool GcodeRunner::idle() const {
    return active() && head_ == tail_ && !replaying() && !joined_ && !waiting_ && !held_ && !reposition_;
}

bool GcodeRunner::hold() {
    if (!active() || held_) return false;
    held_ = true;
    resume_ = false;
    // Moves may still be running after their joined moves were ended (before a pause or a
    // pen change): those stop too, and what's left of them is sent again.
    stopping_ = joined_ || out_->moving();
    return stopping_;
}

void GcodeRunner::resume() {
    if (held_) resume_ = true;
}

void GcodeRunner::cancel_moves() {
    if (!active()) return;
    head_ = tail_;
    h_tail_ = h_sent_;  // nothing to send again
    waiting_ = held_ = resume_ = stopping_ = false;
    reposition_ = true;  // carry on from where the motors stop
}

void GcodeRunner::move(const gcode::Move& m) { push({Kind::Move, false, 0, m}); }
void GcodeRunner::pause(double seconds) { push({Kind::Pause, false, seconds, {}}); }
void GcodeRunner::pen(bool down) { push({Kind::Pen, down, 0, {}}); }

void GcodeRunner::push(const Item& item) {
    if (tail_ - head_ == kQueue) {
        overflow_ = true;
        return;
    }
    items_[tail_++ % kQueue] = item;
    ++pushed_;
    if (item.kind == Kind::Move) {
        const auto mix = [](uint64_t& h, const void* data, size_t size) {
            for (size_t i = 0; i < size; ++i) h = (h ^ static_cast<const uint8_t*>(data)[i]) * 1099511628211ull;
        };
        mix(fingerprint_, item.move.steps, sizeof(int32_t) * 2);
        mix(fingerprint_, &item.move.speed, sizeof item.move.speed);
        mix(steps_fingerprint_, item.move.steps, sizeof(int32_t) * 2);
    }
    const uint64_t now = out_->now_us();
    if (now - fed_us_ >= kFeedUs) {
        fed_us_ = now;
        out_->keep_fed();
    }
}

void GcodeRunner::take_fingerprints(uint64_t& moves, uint64_t& steps) {
    moves = fingerprint_;
    steps = steps_fingerprint_;
    fingerprint_ = steps_fingerprint_ = kFnvStart;
}

// ---- History, for a feed hold ----

void GcodeRunner::history_begin() {
    if (!history_) return;
    h_head_ = h_sent_;  // what went before has been made; anything to send again stays
    for (int i = 0; i < 2; ++i) {
        h_base_position_[i] = out_->position(i);
        h_base_steps_[i] = 0;
    }
}

void GcodeRunner::record(const gcode::Move& m) {
    if (!history_) return;
    if (h_tail_ - h_head_ == MoveHistory::kSize) {  // forget the oldest: it was made long ago
        const gcode::Move& old = history_->moves[h_head_ % MoveHistory::kSize];
        for (int i = 0; i < 2; ++i) {
            h_base_position_[i] += old.steps[i];
            h_base_steps_[i] += magnitude(old.steps[i]);
        }
        ++h_head_;
    }
    history_->moves[h_tail_ % MoveHistory::kSize] = m;
    ++h_tail_;
    h_sent_ = h_tail_;
}

bool GcodeRunner::find_rest() {
    if (!history_) return h_sent_ == h_tail_;
    uint64_t made[2];
    out_->steps_made(made);
    if (made[0] < h_base_steps_[0] || made[1] < h_base_steps_[1]) return false;  // too far back
    uint64_t steps[2] = {h_base_steps_[0], h_base_steps_[1]};
    int64_t at[2] = {h_base_position_[0], h_base_position_[1]};
    uint32_t k = h_head_;
    for (; k != h_sent_; ++k) {  // the first move not made in full
        const gcode::Move& m = history_->moves[k % MoveHistory::kSize];
        const uint64_t after[2] = {steps[0] + magnitude(m.steps[0]), steps[1] + magnitude(m.steps[1])};
        if (after[0] > made[0] || after[1] > made[1]) break;
        for (int i = 0; i < 2; ++i) steps[i] = after[i], at[i] += m.steps[i];
    }
    if (k != h_sent_) {  // what's left of it: from where the motors stopped to its end
        gcode::Move& m = history_->moves[k % MoveHistory::kSize];
        bool any = false;
        for (int i = 0; i < 2; ++i) {
            const int64_t left = at[i] + m.steps[i] - out_->position(i);
            m.steps[i] = static_cast<int32_t>(left);
            any |= left != 0;
        }
        if (!any) ++k;
    }
    h_head_ = h_sent_ = k;  // send again from here
    return true;
}

// ---- The main loop ----

void GcodeRunner::poll() {
    if (!active()) return;
    const uint64_t now = out_->now_us();
    if (held_) {
        if (stopping_) {
            if (out_->moving()) return;  // still braking
            stopping_ = joined_ = false;
            if (!find_rest()) return fail("the hold came too late to carry on: stopped");
        }
        if (!resume_) return;
        held_ = resume_ = false;
    }
    if (reposition_) {
        if (out_->moving()) return;
        joined_ = false;
        int64_t at[2] = {out_->position(0), out_->position(1)};
        parser_->set_position(at, parser_->pen_down());
        reposition_ = jogging_ = false;
        return;
    }
    if (!replaying() && head_ != tail_ && stop_here(items_[head_ % kQueue])) {
        // End the joined moves, wait for the motors to stop, move the pen if it's a pen
        // change, then wait the time.
        const Item& item = items_[head_ % kQueue];
        if (joined_) {
            if (const char* error = out_->end()) return fail(error);
            joined_ = false;
        }
        if (!waiting_) {
            if (out_->moving()) return;
            double seconds = item.seconds;
            if (item.kind == Kind::Pen) {
                if (const char* error = out_->pen(item.down, seconds)) return fail(error);
            }
            waiting_ = true;
            pause_until_ = now + static_cast<uint64_t>(seconds * 1e6);
        }
        if (now < pause_until_) return;
        waiting_ = false;
        ++head_;
        return;
    }
    if (replaying() || head_ != tail_) {
        if (!joined_) {
            if (out_->moving()) return;  // the last joined moves are still braking
            if (const char* error = out_->begin(accel_, corner_, weight_)) return fail(error);
            joined_ = true;
            history_begin();
        }
        const uint32_t most = out_->max_batch();
        gcode::Move batch[16];
        while (true) {
            const uint32_t free = out_->free_moves();
            uint32_t count = 0, again = 0, fresh = 0;
            while (count < most && count < 16 && count < free) {
                if (history_ && h_sent_ + again != h_tail_) {  // moves sent again come first
                    batch[count++] = history_->moves[(h_sent_ + again++) % MoveHistory::kSize];
                } else if (head_ + fresh != tail_ && !stop_here(items_[(head_ + fresh) % kQueue])) {
                    batch[count++] = items_[(head_ + fresh++) % kQueue].move;
                } else {
                    break;
                }
            }
            if (!count) break;
            if (const char* error = out_->add(batch, count)) return fail(error);
            h_sent_ += again;
            for (uint32_t i = 0; i < fresh; ++i) record(items_[(head_ + i) % kQueue].move);
            head_ += fresh;
        }
        return;
    }
    if (stream_) {
        // Nothing more to send: end the joined moves once the motors are at rest, so the
        // board shows idle. More lines begin new ones.
        if (joined_ && out_->resting()) {
            if (const char* error = out_->end()) return fail(error);
            joined_ = false;
        }
        if (jogging_ && !joined_ && !out_->moving()) jogging_ = false;
        return;
    }
    if (ending_) {
        if (joined_) {
            if (const char* error = out_->end()) return fail(error);
            joined_ = false;
        }
        if (out_->moving()) return;
        state_ = State::Done;
        finished_ = true;
    }
}
