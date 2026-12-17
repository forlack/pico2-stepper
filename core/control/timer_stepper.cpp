#include "timer_stepper.hpp"

#include <algorithm>

namespace {
// Coil patterns, 4 bits each with IN1 = bit 0, as on the Pico (src/config.hpp).
constexpr uint32_t kHalfStepCoils = 0x98C46231;  // 1, 1+2, 2, 2+3, 3, 3+4, 4, 4+1
constexpr uint32_t kFullStepCoils = 0x9C639C63;  // 1+2, 2+3, 3+4, 4+1, twice
constexpr double kStepGapUs = 4;                 // shortest time between two steps of one axis
}  // namespace

const char* step_result_name(StepResult r) {
    switch (r) {
        case StepResult::None: return "none";
        case StepResult::Complete: return "complete";
        case StepResult::Stopped: return "stopped";
        case StepResult::Aborted: return "aborted";
        case StepResult::Underrun: return "underrun";
        case StepResult::HostTimeout: return "host_timeout";
    }
    return "unknown";
}

// ---- Pins ----

uint32_t TimerStepper::coil_pattern(const Axis& a) const {
    const uint32_t table = a.cfg.half ? kHalfStepCoils : kFullStepCoils;
    return (table >> (4 * static_cast<uint32_t>((a.position + a.coil_phase) & 7))) & 0xF;
}

void TimerStepper::set_coils(int i, bool on) {
    const Axis& a = axes_list_[i];
    p_.write_coils(a.cfg.coils, on ? coil_pattern(a) : 0);
}

void TimerStepper::set_enable(bool on) {
    for (int i = 0; i < axes_; ++i) {
        const AxisConfig& c = axes_list_[i].cfg;
        if (c.type == AxisType::A4988 && c.enable >= 0) p_.pin_write(c.enable, on != c.enable_low);
    }
}

const char* TimerStepper::start(const Machine& m) {
    {
        Locked lock(p_);
        if (moving_) return "moving";
        if (enabled_) return "disable the driver first";
    }
    if (dry_run_) set_dry_run(false);
    // Pins the new machine doesn't use stay as they are: EN off, STEP, DIR and coils low.
    axes_ = m.xy() ? 2 : 1;
    for (int i = 0; i < 2; ++i) {
        Axis& a = axes_list_[i];
        a.cfg = i < axes_ ? m.axis[i] : AxisConfig{};
        a.idle = true;
        if (a.cfg.type == AxisType::A4988) {
            if (a.cfg.enable >= 0) p_.pin_output(a.cfg.enable, a.cfg.enable_low);  // off
            p_.pin_output(a.cfg.step, false);
            p_.pin_output(a.cfg.dir, false);
            a.dir = 1;
        } else if (a.cfg.type == AxisType::Uln2003) {
            for (int pin : a.cfg.coils) p_.pin_output(pin, false);
        }
    }
    started_ = true;
    result_ = StepResult::None;
    return nullptr;
}

// ---- Driver ----

const char* TimerStepper::enable() {
    {
        Locked lock(p_);
        if (!started_) return "no machine";
        if (dry_run_) return "dry run is on";
        if (enabled_) return nullptr;
        if (moving_) return "moving";
        for (int i = 0; i < axes_; ++i) {
            if (uln(i)) set_coils(i, true);
        }
        set_enable(true);
        enabled_ = true;
    }
    p_.delay_us(kEnableDelayUs);
    return nullptr;
}

const char* TimerStepper::disable() {
    Locked lock(p_);
    if (moving_) return "moving: use stop or abort first";
    for (int i = 0; i < axes_; ++i) {
        if (uln(i)) set_coils(i, false);           // the gearbox holds the shaft
        else if (enabled_) position_certain_ = false;  // this shaft can now turn freely
    }
    set_enable(false);
    enabled_ = false;
    return nullptr;
}

const char* TimerStepper::set_dry_run(bool on) {
    Locked lock(p_);
    if (moving_) return "moving";
    if (on && enabled_) return "disable the driver first";
    // Dry-run steps don't move the motors, so go back to the positions from before.
    if (on != dry_run_) {
        for (int i = 0; i < 2; ++i) {
            Axis& a = axes_list_[i];
            if (on) position_before_dry_[i] = a.position;
            else a.position = position_before_dry_[i];
        }
        position_certain_ = false;
    }
    dry_run_ = on;
    return nullptr;
}

const char* TimerStepper::zero() {
    Locked lock(p_);
    if (moving_) return "moving";
    for (Axis& a : axes_list_) {
        a.coil_phase += a.position;  // the coils stay where they are
        a.position = 0;
    }
    position_certain_ = true;
    return nullptr;
}

// ---- Joined moves ----

const char* TimerStepper::begin_joined(double accel, double corner_speed, double y_weight,
                                       double limit_us, uint32_t queue_us) {
    Locked lock(p_);
    if (!started_) return "no machine";
    if (moving_) return "already moving";
    if (!enabled_ && !dry_run_) return "driver disabled: send enable, or dry on";
    const double per_us = p_.timer_hz() / 1e6;
    MotionConfig config;
    config.clock_hz = p_.timer_hz();
    config.accel = accel;
    config.corner_speed = corner_speed;
    config.tolerance = limit_us * per_us;
    config.min_gap = kStepGapUs * per_us;
    config.weight[0] = 1;
    config.weight[1] = static_cast<float>(axes_ == 2 ? y_weight : 1);
    planner_.begin_live(config);
    // The planner plans past what the rings hold, so there's always more to commit.
    planner_.set_queue(static_cast<int64_t>(per_us * std::max<uint32_t>(queue_us, commit_us_ + 10000)));
    commit_ticks_ = static_cast<int64_t>(per_us * commit_us_);
    for (Axis& a : axes_list_) {
        a.head = a.tail = 0;
        a.steps = 0;
    }
    segment_running_ = prefilling_ = stop_requested_ = finished_event_ = false;
    output_running_ = false;
    output_done_ = false;
    underrun_ = false;
    result_ = StepResult::None;
    segments_ = 0;
    start_us_ = elapsed_before_ = elapsed_us_ = 0;
    moving_ = true;
    return nullptr;
}

const char* TimerStepper::add_joined(const Move* moves, uint32_t count) {
    Locked lock(p_);
    if (!moving_) return "joined moves have not been started";
    if (planner_.finished()) return "joined moves are ending";
    if (count > LookAhead<kAxes>::kWindow - planner_.waiting()) return "queue full";
    for (uint32_t i = 0; i < count; ++i) {
        const Move& m = moves[i];
        if ((m.d[0] == 0 && m.d[1] == 0) || !(m.speed > 0) || (axes_ == 1 && m.d[1])) return "bad joined move";
        for (int32_t d : m.d) {
            if (d > kMaxSteps || d < -kMaxSteps) return "bad joined move";
        }
    }
    if (!planner_.waiting()) first_waiting_us_ = p_.now_us();
    for (uint32_t i = 0; i < count; ++i) {
        AxisMove m{};
        m.d[0] = static_cast<float>(moves[i].d[0]);
        m.d[1] = static_cast<float>(moves[i].d[1]);
        m.speed = static_cast<float>(moves[i].speed);
        planner_.add(m);
    }
    return nullptr;
}

const char* TimerStepper::end_joined() {
    Locked lock(p_);
    if (!moving_) return "joined moves have not been started";
    planner_.finish();
    return nullptr;
}

bool TimerStepper::joined_active() {
    Locked lock(p_);
    return moving_;
}

bool TimerStepper::resting() {
    Locked lock(p_);
    return moving_ && !segment_running_ && !stop_requested_ && !planner_.finished() && !planner_.waiting();
}

uint32_t TimerStepper::free_moves() {
    Locked lock(p_);
    return moving_ ? LookAhead<kAxes>::kWindow - planner_.waiting() : 0;
}

void TimerStepper::stop(StepResult reason) {
    Locked lock(p_);
    if (!moving_ || stop_requested_) return;
    stop_requested_ = true;
    stop_reason_ = reason;
    if (!segment_running_ || prefilling_) {  // nothing has gone out. The next poll finishes
        planner_.cancel();
        segment_running_ = prefilling_ = false;
        return;
    }
    planner_.stop();
}

void TimerStepper::abort() {
    if (moving_) halt(StepResult::Aborted);
}

// ---- Planning: the main loop ----

int64_t TimerStepper::played_ticks() {
    const uint64_t now = p_.ticks();
    return now > start_tick_ ? static_cast<int64_t>(now - start_tick_) : 0;
}

void TimerStepper::poll() {
    if (!output_running_) {
        perf_last_poll_us_ = 0;
    } else {
        const uint64_t us = p_.now_us();
        if (perf_last_poll_us_ && us - perf_last_poll_us_ > perf_gap_max_us_) perf_gap_max_us_ = us - perf_last_poll_us_;
        perf_last_poll_us_ = us;
    }
    if (!moving_) return;
    if (underrun_) {
        halt(StepResult::Underrun);
        return;
    }
    if (!segment_running_) {
        const uint32_t waiting = planner_.waiting();
        if (waiting && (planner_.finished() || waiting >= LookAhead<kAxes>::kWindow ||
                        p_.now_us() - first_waiting_us_ >= kStartDelayUs)) {
            start_segment();
        } else {
            if (planner_.finished() && !waiting) {
                Locked lock(p_);
                finish(stop_requested_ ? stop_reason_ : StepResult::Complete);
            }
            return;
        }
    }
    const uint64_t budget_end = p_.now_us() + kPlanBudgetUs;
    if (prefilling_) {  // plan the first packets before anything goes out
        while (planner_.work()) {
            if (p_.now_us() >= budget_end) return;  // more next time
        }
        prefilling_ = false;
        start_output();
        return;
    }
    if (output_done_) {  // every axis has made its last step
        Locked lock(p_);
        output_running_ = false;
        segment_running_ = false;
        elapsed_before_ += p_.now_us() - start_us_;
        start_us_ = 0;
        return;  // the next poll starts another segment, or finishes
    }
    const int64_t now = played_ticks();
    for (int i = 0; i < axes_; ++i) {
        const Axis& a = axes_list_[i];
        if (!a.no_more && a.committed - now < perf_lead_min_) perf_lead_min_ = a.committed - now;
    }
    planner_.set_played(now);
    for (int i = 0; i < 2; ++i) send(i, now);
    while (p_.now_us() < budget_end && planner_.work()) {
        for (int i = 0; i < 2; ++i) send(i, now);
    }
}

void TimerStepper::start_segment() {
    planner_.start_segment();
    planner_.set_played(0);
    for (Axis& a : axes_list_) {
        a.head = a.tail = 0;
        a.committed = 0;
        a.no_more = false;
        a.idle = true;
    }
    output_done_ = false;
    underrun_ = false;
    segment_running_ = prefilling_ = true;
    ++segments_;
}

// Moves packets to the ring until this axis has commit_us_ of motion ahead of `now`.
void TimerStepper::send(int i, int64_t now) {
    Axis& a = axes_list_[i];
    while (a.committed < now + commit_ticks_ && a.head - a.tail < kRing) {
        const MultiAxis::Packet* p = planner_.next_to_send(i);
        if (!p) break;
        a.ring[a.head % kRing] = {p->count, p->period, p->forward, p->when};
        a.committed = p->when + static_cast<int64_t>(p->period) * (p->count ? p->count : 1);
        a.head = a.head + 1;  // after the packet is written
        planner_.sent(i);
    }
    if (planner_.axis_done(i)) a.no_more = true;
}

// Every axis starts at the same segment time, kLeadUs from now.
void TimerStepper::start_output() {
    for (int i = 0; i < 2; ++i) send(i, 0);
    Locked lock(p_);
    int64_t first = INT64_MAX;
    for (Axis& a : axes_list_) {
        a.idle = false;
        if (!pop(a)) {
            a.idle = true;  // nothing at all for this axis
            continue;
        }
        a.done = 0;
        if (a.now.count) {
            a.dir = a.now.forward ? 1 : -1;
            if (a.cfg.type == AxisType::A4988 && !dry_run_) p_.pin_write(a.cfg.dir, a.now.forward);
        }
        a.next = a.now.when + a.now.period;
        first = std::min(first, a.next);
    }
    start_us_ = p_.now_us();
    start_tick_ = p_.ticks() + static_cast<uint64_t>(p_.timer_hz() / 1e6 * kLeadUs);
    if (first == INT64_MAX) {
        output_done_ = true;
        return;
    }
    output_running_ = true;
    event_ = first;
    p_.arm(start_tick_ + static_cast<uint64_t>(first));
}

// ---- Steps: the timer interrupt ----

bool TimerStepper::pop(Axis& a) {
    const uint32_t tail = a.tail;
    if (tail == a.head) return false;
    a.now = a.ring[tail % kRing];
    a.tail = tail + 1;
    return true;
}

void TimerStepper::make_step(Axis& a) {
    a.position = a.position + a.dir;
    a.steps = a.steps + 1;
    if (dry_run_) return;
    if (a.cfg.type == AxisType::Uln2003) p_.write_coils(a.cfg.coils, coil_pattern(a));
    else p_.step_pulse(a.cfg.step);
}

// After an event of this axis: its next one, from this packet or the next.
void TimerStepper::advance(Axis& a) {
    if (a.now.count && a.done < a.now.count) {
        a.next = a.now.when + static_cast<int64_t>(a.now.period) * (a.done + 1);
        return;
    }
    if (!pop(a)) {
        a.idle = true;
        if (!a.no_more) underrun_ = true;  // it ran out while more was coming
        return;
    }
    a.done = 0;
    if (a.now.count) {
        const int dir = a.now.forward ? 1 : -1;
        if (dir != a.dir) {
            a.dir = dir;
            // At least one period before its first step, so DIR has time to settle.
            if (a.cfg.type == AxisType::A4988 && !dry_run_) p_.pin_write(a.cfg.dir, a.now.forward);
        }
    }
    a.next = a.now.when + a.now.period;
}

void TimerStepper::on_timer() {
    if (!output_running_) return;
    const int64_t t = event_;
    for (int i = 0; i < 2; ++i) {
        Axis& a = axes_list_[i];
        if (a.idle || a.next != t) continue;
        if (a.now.count) {
            make_step(a);
            ++a.done;
        }
        advance(a);
    }
    if (underrun_) {
        output_running_ = false;  // poll() halts
        return;
    }
    int64_t next = INT64_MAX;
    for (const Axis& a : axes_list_) {
        if (!a.idle) next = std::min(next, a.next);
    }
    if (next == INT64_MAX) {
        output_running_ = false;
        output_done_ = true;
        return;
    }
    event_ = next;
    p_.arm(start_tick_ + static_cast<uint64_t>(next));
}

// ---- Stopping ----

void TimerStepper::halt(StepResult result) {
    if (result == StepResult::Underrun) ++perf_underruns_;
    Locked lock(p_);
    p_.disarm();
    output_running_ = false;
    for (Axis& a : axes_list_) {
        a.head = a.tail = 0;
        a.idle = true;
    }
    planner_.cancel();
    prefilling_ = false;
    finish(result);
}

// With the lock held.
void TimerStepper::finish(StepResult result) {
    // An underrun or abort can cut a move short, but every step made was counted.
    if (result == StepResult::Underrun || result == StepResult::Aborted) position_certain_ = false;
    elapsed_us_ = elapsed_before_ + (start_us_ ? p_.now_us() - start_us_ : 0);
    segment_running_ = false;
    output_running_ = false;
    start_us_ = 0;
    result_ = result;
    moving_ = false;
    finished_event_ = true;
}

// ---- Status ----

TimerStatus TimerStepper::status() {
    Locked lock(p_);
    TimerStatus s{};
    s.enabled = enabled_;
    s.dry_run = dry_run_;
    s.moving = moving_;
    s.position_certain = position_certain_;
    for (int i = 0; i < 2; ++i) {
        const Axis& a = axes_list_[i];
        s.position[i] = a.position;
        s.steps[i] = a.steps;
        s.coils[i] = i < axes_ && uln(i) && (enabled_ || dry_run_) ? coil_pattern(a) : 0;
    }
    s.free_moves = moving_ ? LookAhead<kAxes>::kWindow - planner_.waiting() : 0;
    s.segments = segments_;
    s.late_steps = planner_.late_steps(0) + planner_.late_steps(1);
    s.elapsed_us = moving_ ? elapsed_before_ + (start_us_ ? p_.now_us() - start_us_ : 0) : elapsed_us_;
    s.result = result_;
    return s;
}

TimerStepper::Perf TimerStepper::take_perf() {
    const double per_us = p_.timer_hz() / 1e6;
    Perf out{perf_lead_min_ == INT64_MAX ? -1 : static_cast<int64_t>(perf_lead_min_ / per_us), perf_gap_max_us_,
             perf_underruns_};
    perf_lead_min_ = INT64_MAX;
    perf_gap_max_us_ = 0;
    perf_underruns_ = 0;
    return out;
}

bool TimerStepper::take_finished() {
    Locked lock(p_);
    const bool event = finished_event_;
    finished_event_ = false;
    return event;
}
