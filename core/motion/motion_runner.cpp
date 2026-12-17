#include "motion_runner.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace motion {
namespace {
const gcode::Kinematics kCartesian;
uint64_t magnitude(int64_t v) { return static_cast<uint64_t>(v < 0 ? -v : v); }
}  // namespace

const char* MotionRunner::begin(const Machine& m, const Limits& limits, JoinedOutput& out,
                                const gcode::Kinematics* kinematics) {
    if (active()) return "a motion stream is already running";
    if (!m.has_motion()) return "the config has no steps, mm and limits: save one first";
    if (out.moving()) return "moving";
    axes_ = m.xy() ? 2 : 1;
    limits_ = limits;
    has_pen_ = m.pen.pin >= 0;
    pen_down_ = has_pen_ && out.pen_down();
    if (!kinematics && m.wall.on) {
        wall_ = gcode::WallPlotter(m.wall.left, m.wall.right, m.wall.segment);
        kinematics = &wall_;
    }
    kin_ = kinematics ? kinematics : &kCartesian;
    real motors[kMaxAxes] = {0, 0};
    for (int i = 0; i < axes_; ++i) {
        const real k = spm_[i] = real(m.axis[i].steps_per_mm());
        tops_[i] = std::fmin(real(m.axis_velocity(i)) * k, real(limits_.max_speed)) / k;
        planned_[i] = out.position(i);
        motors[i] = real(planned_[i]) / k;
        offset_[i] = 0;
    }
    real xy[kMaxAxes] = {0, 0};
    kin_->from_motors(motors, xy, axes_);
    for (int i = 0; i < axes_; ++i) position_[i] = xy[i];
    top_ = tops_[0] * spm_[0];
    path_speed_ = real(m.max_velocity);
    max_path_speed_ = real(limits_.max_path_speed);
    feed_ = -1;

    const double per_mm = m.axis[0].steps_per_mm();
    accel_ = m.accel() * per_mm;
    corner_ = m.corner * per_mm;
    weight_ = axes_ == 2 ? per_mm / m.axis[1].steps_per_mm() : 1.0;

    out_ = &out;
    head_ = tail_ = ops_ = 0;
    h_head_ = h_sent_ = h_tail_ = 0;
    ending_ = joined_ = overflow_ = finished_ = waiting_ = false;
    held_ = resume_ = stopping_ = false;
    pause_until_ = 0;
    error_ = nullptr;
    state_ = State::Running;
    return nullptr;
}

const char* MotionRunner::exec(const BinCartesianOp& op) {
    if (!active() || ending_) return "no stream is running: send stream begin";
    if (room() < kOpRoom) return "busy";
    ++ops_;
    const char* err = nullptr;
    if (op.op == 1 || op.op == 2) {
        err = move_xy(op.op == 2, op.x, op.y, (op.flags & 1) != 0, op.feed);
    } else if (op.op == 3) {
        if (has_pen_) {
            const bool down = op.x != 0.0f;
            if (down != pen_down_) {
                pen_down_ = down;
                push({Kind::Pen, down, 0, {}});
            }
        }
    } else if (op.op == 4) {
        if (op.x < 0.0f) err = "pause time must be 0 or more";
        else if (op.x > 3600.0f) err = "the longest pause is an hour";
        else push({Kind::Pause, false, static_cast<double>(op.x), {}});
    } else if (op.op == 5) {
        offset_[0] = position_[0] - static_cast<double>(op.x);
        if (axes_ == 2) offset_[1] = position_[1] - static_cast<double>(op.y);
    } else if (op.op == 6) {
        end();
    } else {
        err = "unknown binary cartesian op";
    }
    if (overflow_) {
        fail("a move made too many segments");
        return error_;
    }
    return err;
}

const char* MotionRunner::move_xy(bool rapid, double x, double y, bool has_feed, double feed_mm_min) {
    if (has_feed) {
        if (!(feed_mm_min > 0)) return "feed must be more than 0";
        feed_ = real(feed_mm_min / 60.0);
    }
    if (!rapid && feed_ < 0) return "linear move needs a feed rate first";
    double from[kMaxAxes] = {position_[0], position_[1]};
    double target[kMaxAxes] = {x + offset_[0], axes_ == 2 ? y + offset_[1] : position_[1]};
    real from_real[kMaxAxes] = {real(from[0]), real(from[1])};
    real target_real[kMaxAxes] = {real(target[0]), real(target[1])};
    const bool linear = kin_->linear();
    int pieces = linear ? 1 : std::max(1, kin_->segments(from_real, target_real, axes_));
    pieces = std::min(pieces, kMaxSegments);
    const int64_t longest = axes_ == 2 ? limits_.max_xy_steps : limits_.max_steps;
    real last_motors[kMaxAxes] = {0, 0};
    if (!linear && !kin_->to_motors(from_real, last_motors, axes_)) return "this point can't be reached";

    for (int piece = 1; piece <= pieces; ++piece) {
        double end_pt[kMaxAxes];
        real end_real[kMaxAxes], motors[kMaxAxes];
        for (int i = 0; i < axes_; ++i) {
            end_pt[i] = piece == pieces ? target[i] : from[i] + (target[i] - from[i]) * piece / pieces;
            end_real[i] = real(end_pt[i]);
        }
        if (!kin_->to_motors(end_real, motors, axes_)) return "this point can't be reached";
        int64_t new_planned[kMaxAxes] = {0, 0}, steps[kMaxAxes] = {0, 0};
        real mm[kMaxAxes] = {0, 0};
        bool moved = false;
        for (int i = 0; i < axes_; ++i) {
            const real k = spm_[i];
            new_planned[i] = static_cast<int64_t>(std::nearbyint(motors[i] * k));
            steps[i] = new_planned[i] - planned_[i];
            mm[i] = real(steps[i]) / k;
            moved |= steps[i] != 0;
        }
        for (int i = 0; i < axes_; ++i) {
            if (steps[i] > longest || steps[i] < -longest) return "this move is too long";
        }
        // sqrt of sum of squares (not hypot) to match gcode.py / kinematics.js to the bit.
        const real len = axes_ == 2 ? std::sqrt(mm[0] * mm[0] + mm[1] * mm[1]) : std::fabs(mm[0]);
        real cap = 0;
        bool capped = false;
        for (int i = 0; i < axes_; ++i) {
            if (!steps[i]) continue;
            const real c = tops_[i] * len / std::fabs(mm[i]);
            cap = capped ? std::fmin(cap, c) : c;
            capped = true;
        }
        if (!capped) cap = tops_[0];
        if (path_speed_ > 0) cap = std::fmin(cap, path_speed_);
        real ratio = 1;
        if (!linear) {
            real drawn = 0, travelled = 0;
            for (int i = 0; i < axes_; ++i) {
                const real a = real(end_pt[i] - position_[i]), b = motors[i] - last_motors[i];
                drawn += a * a;
                travelled += b * b;
            }
            if (drawn > 0) ratio = std::sqrt(travelled / drawn);
        }
        const real speed = (feed_ < 0 ? cap : feed_ * ratio) * spm_[0];
        if (speed < 1) return "feed is too slow (under 1 microstep/s)";
        for (int i = 0; i < axes_; ++i) {
            position_[i] = end_pt[i];
            last_motors[i] = motors[i];
        }
        if (!moved) continue;
        const real lim = axes_ == 2 ? std::fmin(cap * spm_[0], max_path_speed_) : top_;
        Move out{};
        for (int i = 0; i < axes_; ++i) {
            out.steps[i] = static_cast<int32_t>(steps[i]);
            planned_[i] = new_planned[i];
        }
        out.slowed = speed > lim * real(1 + 1e-5);
        out.speed = std::fmin(speed, lim);
        push({Kind::Move, false, 0, out});
    }
    return nullptr;
}

void MotionRunner::end() {
    if (active()) ending_ = true;
}

void MotionRunner::cancel() {
    if (!active()) return;
    head_ = tail_;
    state_ = State::Failed;
    error_ = "stopped";
    finished_ = true;
    joined_ = false;
}

void MotionRunner::reset() {
    head_ = tail_;
    h_head_ = h_sent_ = h_tail_ = 0;
    state_ = State::Idle;
    ending_ = joined_ = waiting_ = held_ = resume_ = stopping_ = finished_ = false;
}

void MotionRunner::fail(const char* error) {
    error_ = error;
    head_ = tail_;
    if (joined_) out_->end();
    joined_ = false;
    state_ = State::Failed;
    finished_ = true;
}

bool MotionRunner::take_finished() {
    const bool was = finished_;
    finished_ = false;
    return was;
}

bool MotionRunner::idle() const {
    return active() && head_ == tail_ && !replaying() && !joined_ && !waiting_ && !held_;
}

bool MotionRunner::hold() {
    if (!active() || held_) return false;
    held_ = true;
    resume_ = false;
    stopping_ = joined_ || out_->moving();
    return stopping_;
}

void MotionRunner::resume() {
    if (held_) resume_ = true;
}

void MotionRunner::push(const Item& item) {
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

void MotionRunner::take_fingerprints(uint64_t& moves, uint64_t& steps) {
    moves = fingerprint_;
    steps = steps_fingerprint_;
    fingerprint_ = steps_fingerprint_ = kFnvStart;
}

// ---- Move history for feed hold ----

void MotionRunner::history_begin() {
    if (!history_) return;
    h_head_ = h_sent_;
    for (int i = 0; i < 2; ++i) {
        h_base_position_[i] = out_->position(i);
        h_base_steps_[i] = 0;
    }
}

void MotionRunner::record(const Move& m) {
    if (!history_) return;
    if (h_tail_ - h_head_ == MoveHistory::kSize) {
        const Move& old = history_->moves[h_head_ % MoveHistory::kSize];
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

bool MotionRunner::find_rest() {
    if (!history_) return h_sent_ == h_tail_;
    uint64_t made[2];
    out_->steps_made(made);
    if (made[0] < h_base_steps_[0] || made[1] < h_base_steps_[1]) return false;
    uint64_t steps[2] = {h_base_steps_[0], h_base_steps_[1]};
    int64_t at[2] = {h_base_position_[0], h_base_position_[1]};
    uint32_t k = h_head_;
    for (; k != h_sent_; ++k) {
        const Move& m = history_->moves[k % MoveHistory::kSize];
        const uint64_t after[2] = {steps[0] + magnitude(m.steps[0]), steps[1] + magnitude(m.steps[1])};
        if (after[0] > made[0] || after[1] > made[1]) break;
        for (int i = 0; i < 2; ++i) steps[i] = after[i], at[i] += m.steps[i];
    }
    if (k != h_sent_) {
        Move& m = history_->moves[k % MoveHistory::kSize];
        bool any = false;
        for (int i = 0; i < 2; ++i) {
            const int64_t left = at[i] + m.steps[i] - out_->position(i);
            m.steps[i] = static_cast<int32_t>(left);
            any |= left != 0;
        }
        if (!any) ++k;
    }
    h_head_ = h_sent_ = k;
    return true;
}

// ---- Main loop ----

void MotionRunner::poll() {
    if (!active()) return;
    const uint64_t now = out_->now_us();
    if (held_) {
        if (stopping_) {
            if (out_->moving()) return;
            stopping_ = joined_ = false;
            if (!find_rest()) return fail("the hold came too late to carry on: stopped");
        }
        if (!resume_) return;
        held_ = resume_ = false;
    }
    if (!replaying() && head_ != tail_ && stop_here(items_[head_ % kQueue])) {
        const Item& item = items_[head_ % kQueue];
        if (joined_) {
            if (const char* err = out_->end()) return fail(err);
            joined_ = false;
        }
        if (!waiting_) {
            if (out_->moving()) return;
            double seconds = item.seconds;
            if (item.kind == Kind::Pen) {
                if (const char* err = out_->pen(item.down, seconds)) return fail(err);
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
            if (out_->moving()) return;
            if (const char* err = out_->begin(accel_, corner_, weight_)) return fail(err);
            joined_ = true;
            history_begin();
        }
        const uint32_t most = out_->max_batch();
        Move batch[16];
        while (true) {
            const uint32_t free = out_->free_moves();
            uint32_t count = 0, again = 0, fresh = 0;
            while (count < most && count < 16 && count < free) {
                if (history_ && h_sent_ + again != h_tail_) {
                    batch[count++] = history_->moves[(h_sent_ + again++) % MoveHistory::kSize];
                } else if (head_ + fresh != tail_ && !stop_here(items_[(head_ + fresh) % kQueue])) {
                    batch[count++] = items_[(head_ + fresh++) % kQueue].move;
                } else {
                    break;
                }
            }
            if (!count) break;
            if (const char* err = out_->add(batch, count)) return fail(err);
            h_sent_ += again;
            for (uint32_t i = 0; i < fresh; ++i) record(items_[(head_ + i) % kQueue].move);
            head_ += fresh;
        }
        return;
    }
    if (ending_) {
        if (joined_) {
            if (const char* err = out_->end()) return fail(err);
            joined_ = false;
        }
        if (out_->moving()) return;
        state_ = State::Done;
        finished_ = true;
    }
}
}  // namespace motion
