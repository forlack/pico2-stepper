#include "gcode_runner.hpp"

#include <new>

const char* GcodeRunner::begin(const Machine& m, const gcode::Limits& limits, JoinedOutput& out,
                               bool x_only, const gcode::Kinematics* kinematics) {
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
    s.kinematics = kinematics;
    const double per_mm = s.steps_per_mm[0];
    accel_ = m.accel() * per_mm;
    corner_ = m.corner * per_mm;
    weight_ = s.axes == 2 ? per_mm / s.steps_per_mm[1] : 1;
    if (parser_) parser_->~Parser();
    parser_ = new (parser_space_) gcode::Parser(s, *this);
    out_ = &out;
    head_ = tail_ = lines_ = 0;
    ending_ = joined_ = overflow_ = finished_ = waiting_ = false;
    pause_until_ = 0;
    error_ = nullptr;
    state_ = State::Running;
    return nullptr;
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
    if (status == gcode::Status::End) end();
    return nullptr;
}

void GcodeRunner::end() {
    if (active()) ending_ = true;
}

void GcodeRunner::cancel() {
    if (!active()) return;
    head_ = tail_;
    state_ = State::Failed;
    error_ = "stopped";
    finished_ = true;
    joined_ = false;  // the caller stops the planner, which ends the joined moves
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

void GcodeRunner::move(const gcode::Move& m) { push({false, 0, m}); }
void GcodeRunner::pause(double seconds) { push({true, seconds, {}}); }

void GcodeRunner::push(const Item& item) {
    if (tail_ - head_ == kQueue) {
        overflow_ = true;
        return;
    }
    items_[tail_++ % kQueue] = item;
}

void GcodeRunner::poll() {
    if (!active()) return;
    const uint64_t now = out_->now_us();
    if (head_ != tail_ && items_[head_ % kQueue].pause) {
        // End the joined moves, wait for the motors to stop, then wait the time.
        if (joined_) {
            if (const char* error = out_->end()) return fail(error);
            joined_ = false;
        }
        if (!waiting_) {
            if (out_->moving()) return;
            waiting_ = true;
            pause_until_ = now + static_cast<uint64_t>(items_[head_ % kQueue].seconds * 1e6);
        }
        if (now < pause_until_) return;
        waiting_ = false;
        ++head_;
        return;
    }
    if (head_ != tail_) {
        if (!joined_) {
            if (out_->moving()) return;  // the last joined moves are still braking
            if (const char* error = out_->begin(accel_, corner_, weight_)) return fail(error);
            joined_ = true;
        }
        const uint32_t most = out_->max_batch();
        gcode::Move batch[16];
        while (head_ != tail_ && !items_[head_ % kQueue].pause) {
            uint32_t free = out_->free_moves();
            uint32_t count = 0;
            while (count < most && count < 16 && count < free && head_ + count != tail_ &&
                   !items_[(head_ + count) % kQueue].pause) {
                batch[count] = items_[(head_ + count) % kQueue].move;
                ++count;
            }
            if (!count) break;
            if (const char* error = out_->add(batch, count)) return fail(error);
            head_ += count;
        }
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
