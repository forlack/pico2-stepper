#include "xy_stepper.hpp"

#include <algorithm>

#include "config.hpp"
#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/structs/m33.h"
#include "hardware/sync.h"
#include "pico/stdlib.h"
#include "stepper.pio.h"

namespace {
constexpr uint32_t kOverhead = 7;                 // both programs, see stepper.pio
constexpr uint32_t kUlnStep = 6, kUlnWait = 1;    // xy_uln: period minus L
constexpr uint32_t kStepFixed = 5, kStepWait = 3; // xy_step: the same, plus H for a step
constexpr uint kDmaIrq = DMA_IRQ_2;               // the one-motor driver uses 0 and 1
constexpr uint kDmaIrqIndex = 2;

// Everything is on core 0, so turning off interrupts keeps out the timer and DMA.
class Critical {
public:
    Critical() : state_(save_and_disable_interrupts()) {}
    ~Critical() { restore_interrupts(state_); }
    Critical(const Critical&) = delete;
    Critical& operator=(const Critical&) = delete;
private:
    uint32_t state_;
};
}  // namespace

XyStepper* XyStepper::instance_ = nullptr;

void XyStepper::init() {
    instance_ = this;
    clock_hz_ = clock_get_hz(clk_sys);
    high_delay_ = clock_hz_ / 1000000 * config::kPulseHighUs - 2;
    for (Axis& a : axes_) a.dma = dma_claim_unused_channel(true);
    irq_set_exclusive_handler(kDmaIrq, dma_irq);
    irq_set_priority(kDmaIrq, PICO_HIGHEST_IRQ_PRIORITY);
    irq_set_enabled(kDmaIrq, true);
    hard_assert(add_repeating_timer_us(-config::kRefillPeriodUs, timer_callback, this, &timer_));
}

// ---- Loading and unloading ----

const char* XyStepper::start(bool half_step) {
    if (active_) {  // only the stepping changes
        Critical c;
        if (moving_) return "moving";
        if (enabled_) return "disable the driver first";
        half_step_ = half_step;
        sync_coil_phase();
        return nullptr;
    }
    half_step_ = half_step;
    Axis& x = axes_[kX];
    Axis& y = axes_[kY];
    x.pio = pio0;
    y.pio = pio1;
    x.sm = pio_claim_unused_sm(pio0, true);
    x.counter_sm = pio_claim_unused_sm(pio0, true);
    y.sm = pio_claim_unused_sm(pio1, true);
    y.counter_sm = pio_claim_unused_sm(pio1, true);
    x.offset = pio_add_program(pio0, &xy_uln_program);
    x.counter_offset = pio_add_program(pio0, &step_counter_program);
    y.offset = pio_add_program(pio1, &xy_step_program);
    y.counter_offset = pio_add_program(pio1, &edge_counter_program);

    // X: coils stay plain low outputs until enable.
    pio_sm_config c = xy_uln_program_get_default_config(x.offset);
    sm_config_set_out_pins(&c, config::kCoilPin, config::kCoilPins);
    sm_config_set_in_shift(&c, true, false, 32);   // right: `in isr, 4` rotates ISR
    sm_config_set_out_shift(&c, true, false, 32);  // the step bit comes out first
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
    sm_config_set_clkdiv_int_frac(&c, 1, 0);
    pio_sm_init(pio0, x.sm, x.offset + xy_uln_offset_top, &c);
    pio_sm_set_consecutive_pindirs(pio0, x.sm, config::kCoilPin, config::kCoilPins, true);
    pio_interrupt_clear(pio0, 0);
    pio_sm_config k = step_counter_program_get_default_config(x.counter_offset);
    pio_sm_init(pio0, x.counter_sm, x.counter_offset, &k);
    pio_sm_exec(pio0, x.counter_sm, pio_encode_mov_not(pio_x, pio_null));
    pio_sm_set_enabled(pio0, x.counter_sm, true);
    sync_coil_phase();

    // Y: STEP low and DIR as it is, before PIO takes the pins. EN stays high.
    const uint32_t step = 1u << config::kStepPin, dir = 1u << config::kDirPin;
    pio_sm_set_pins_with_mask(pio1, y.sm, gpio_get(config::kDirPin) ? dir : 0, step | dir);
    pio_sm_set_pindirs_with_mask(pio1, y.sm, step | dir, step | dir);
    pio_gpio_init(pio1, config::kStepPin);
    pio_gpio_init(pio1, config::kDirPin);
    reset_axis_sm(kY);
    pio_sm_config e = edge_counter_program_get_default_config(y.counter_offset);
    sm_config_set_in_pins(&e, config::kStepPin);
    pio_sm_init(pio1, y.counter_sm, y.counter_offset, &e);
    pio_sm_exec(pio1, y.counter_sm, pio_encode_mov_not(pio_x, pio_null));
    pio_sm_set_enabled(pio1, y.counter_sm, true);

    for (Axis& a : axes_) {
        dma_channel_config d = dma_channel_get_default_config(a.dma);
        channel_config_set_transfer_data_size(&d, DMA_SIZE_32);
        channel_config_set_read_increment(&d, true);
        channel_config_set_write_increment(&d, false);
        channel_config_set_dreq(&d, pio_get_dreq(a.pio, a.sm, true));
        dma_channel_configure(a.dma, &d, &a.pio->txf[a.sm], nullptr, 0, false);
        dma_irqn_set_channel_enabled(kDmaIrqIndex, a.dma, true);
        a.head = a.tail = a.dma_words = 0;
    }
    Critical lock;
    enabled_ = dry_run_ = moving_ = false;
    result_ = MoveResult::None;
    active_ = true;
    return nullptr;
}

const char* XyStepper::end() {
    {
        Critical c;
        if (!active_) return nullptr;
        if (moving_) return "moving";
        if (enabled_) return "disable the driver first";
        if (dry_run_) {
            for (int i = 0; i < 2; ++i) position_[i] = position_before_dry_[i];
            dry_run_ = false;
        }
        active_ = false;
    }
    set_coils(false);
    for (Axis& a : axes_) {
        dma_irqn_set_channel_enabled(kDmaIrqIndex, a.dma, false);
        dma_channel_abort(a.dma);
        dma_irqn_acknowledge_channel(kDmaIrqIndex, a.dma);
        pio_sm_set_enabled(a.pio, a.sm, false);
        pio_sm_set_enabled(a.pio, a.counter_sm, false);
    }
    // STEP and DIR become plain low outputs, as the one-motor driver leaves them.
    for (uint pin : {config::kStepPin, config::kDirPin}) {
        gpio_put(pin, false);
        gpio_set_dir(pin, GPIO_OUT);
        gpio_set_function(pin, GPIO_FUNC_SIO);
    }
    Axis& x = axes_[kX];
    Axis& y = axes_[kY];
    pio_remove_program(pio0, &xy_uln_program, x.offset);
    pio_remove_program(pio0, &step_counter_program, x.counter_offset);
    pio_remove_program(pio1, &xy_step_program, y.offset);
    pio_remove_program(pio1, &edge_counter_program, y.counter_offset);
    for (Axis& a : axes_) {
        pio_sm_unclaim(a.pio, a.sm);
        pio_sm_unclaim(a.pio, a.counter_sm);
    }
    pio_interrupt_clear(pio0, 0);
    return nullptr;
}

// Only while the state machine is stopped. X keeps ISR, which holds where the coils are.
void XyStepper::reset_axis_sm(int i) {
    Axis& a = axes_[i];
    pio_sm_set_enabled(a.pio, a.sm, false);
    if (i == kX) {
        pio_sm_clear_fifos(a.pio, a.sm);
        pio_sm_exec(a.pio, a.sm, pio_encode_jmp(a.offset + xy_uln_offset_top));
        return;
    }
    pio_sm_set_pins_with_mask(a.pio, a.sm, 0, 1u << config::kStepPin);
    pio_sm_config c = xy_step_program_get_default_config(a.offset);
    sm_config_set_sideset_pins(&c, config::kStepPin);
    sm_config_set_out_pins(&c, config::kDirPin, 1);
    sm_config_set_out_shift(&c, true, false, 32);
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
    sm_config_set_clkdiv_int_frac(&c, 1, 0);
    pio_sm_init(a.pio, a.sm, a.offset + xy_step_offset_top, &c);
    // Restarting clears ISR, so load the pulse width afterwards.
    pio_sm_put(a.pio, a.sm, high_delay_);
    pio_sm_exec(a.pio, a.sm, pio_encode_pull(false, true));
    pio_sm_exec(a.pio, a.sm, pio_encode_mov(pio_isr, pio_osr));
}

// IN1-IN4 follow xy_uln only while the driver is on.
void XyStepper::set_coils(bool on) {
    for (uint pin = config::kCoilPin; pin < config::kCoilPin + config::kCoilPins; ++pin) {
        if (on) {
            pio_gpio_init(pio0, pin);
        } else {
            gpio_put(pin, false);
            gpio_set_dir(pin, GPIO_OUT);
            gpio_set_function(pin, GPIO_FUNC_SIO);
        }
    }
}

// Only while xy_uln is stopped at its top. The pattern always matches the counted
// position, as in the one-motor driver.
void XyStepper::sync_coil_phase() {
    const Axis& x = axes_[kX];
    const uint32_t pattern = half_step_ ? config::kHalfStepCoils : config::kFullStepCoils;
    const uint32_t shift = 4 * static_cast<uint32_t>((position_[kX] + coil_phase_) & 7);
    pio_sm_set_enabled(pio0, x.sm, false);
    pio_sm_put(pio0, x.sm, shift ? pattern >> shift | pattern << (32 - shift) : pattern);
    pio_sm_exec(pio0, x.sm, pio_encode_pull(false, true));
    pio_sm_exec(pio0, x.sm, pio_encode_mov(pio_isr, pio_osr));
    pio_sm_exec(pio0, x.sm, pio_encode_mov(pio_pins, pio_isr));
}

// ---- Driver ----

const char* XyStepper::enable() {
    {
        Critical c;
        if (!active_) return "X/Y mode is off";
        if (dry_run_) return "dry run is on";
        if (enabled_) return nullptr;
        if (moving_) return "moving";
        sync_coil_phase();
        set_coils(true);
        gpio_put(config::kEnablePin, false);
        enabled_ = true;
    }
    sleep_us(config::kEnableDelayUs);
    return nullptr;
}

const char* XyStepper::disable() {
    Critical c;
    if (moving_) return "moving: use stop or abort first";
    set_coils(false);
    gpio_put(config::kEnablePin, true);
    if (enabled_) position_certain_ = false;  // Y's shaft can now turn freely
    enabled_ = false;
    return nullptr;
}

const char* XyStepper::set_dry_run(bool on) {
    Critical c;
    if (moving_) return "moving";
    if (on && enabled_) return "disable the driver first";
    // Dry-run steps don't move the motors, so go back to the positions from before.
    if (on != dry_run_) {
        for (int i = 0; i < 2; ++i) {
            if (on) position_before_dry_[i] = position_[i];
            else position_[i] = position_before_dry_[i];
        }
        position_certain_ = false;
        if (!on) sync_coil_phase();
    }
    dry_run_ = on;
    return nullptr;
}

const char* XyStepper::zero() {
    Critical c;
    if (moving_) return "moving";
    coil_phase_ += position_[kX];  // the coils stay where they are
    position_[kX] = position_[kY] = 0;
    position_certain_ = true;
    return nullptr;
}

// ---- Joined moves ----

const char* XyStepper::begin_joined(double accel, double corner_speed, double y_weight,
                                    double limit_us, uint32_t queue_us) {
    if (!active_) return "X/Y mode is off";
    Critical c;
    if (moving_) return "already moving";
    if (!enabled_ && !dry_run_) return "driver disabled: send enable, or dry on";
    const double per_us = clock_hz_ / 1e6;
    MotionConfig config;
    config.clock_hz = clock_hz_;
    config.accel = accel;
    config.corner_speed = corner_speed;
    config.tolerance = limit_us * per_us;
    config.min_gap = (config::kPulseHighUs + config::kPulseLowUs) * per_us;
    config.weight[kX] = 1;
    config.weight[kY] = static_cast<float>(y_weight);
    planner_.begin_live(config);
    queue_cycles_ = static_cast<int64_t>(per_us * std::max(queue_us, config::kMinJoinedQueueUs));
    planner_.set_queue(queue_cycles_);
    for (int i = 0; i < 2; ++i) {
        Axis& a = axes_[i];
        a.head = a.tail = a.dma_words = 0;
        a.turn_count = a.sent_steps = 0;
        a.sent_position = 0;
        a.start_count = read_count(i);
    }
    segment_running_ = prefilling_ = stop_requested_ = finished_event_ = false;
    result_ = MoveResult::None;
    segments_ = 0;
    start_us_ = elapsed_before_ = elapsed_us_ = 0;
    moving_ = true;
    return nullptr;
}

const char* XyStepper::add_joined(const Move* moves, uint32_t count) {
    Critical c;
    if (!moving_) return "joined moves have not been started";
    if (planner_.finished()) return "joined moves are ending";
    if (count > LookAhead<kAxes>::kWindow - planner_.waiting()) return "queue full";
    for (uint32_t i = 0; i < count; ++i) {
        const Move& m = moves[i];
        if ((m.d[0] == 0 && m.d[1] == 0) || !(m.speed > 0)) return "bad joined move";
        for (int32_t d : m.d) {
            if (d > kMaxSteps || d < -kMaxSteps) return "bad joined move";
        }
    }
    if (!planner_.waiting()) first_waiting_us_ = time_us_64();
    for (uint32_t i = 0; i < count; ++i) {
        AxisMove m{};
        m.d[kX] = static_cast<float>(moves[i].d[kX]);
        m.d[kY] = static_cast<float>(moves[i].d[kY]);
        m.speed = static_cast<float>(moves[i].speed);
        planner_.add(m);
    }
    return nullptr;
}

const char* XyStepper::end_joined() {
    Critical c;
    if (!moving_) return "joined moves have not been started";
    planner_.finish();
    return nullptr;
}

bool XyStepper::joined_active() {
    Critical c;
    return moving_;
}

void XyStepper::stop(MoveResult reason) {
    Critical c;
    if (!moving_ || stop_requested_) return;
    stop_requested_ = true;
    stop_reason_ = reason;
    if (!segment_running_ || prefilling_) {  // nothing has gone out. The next tick finishes
        planner_.cancel();
        segment_running_ = prefilling_ = false;
        return;
    }
    planner_.stop();
}

void XyStepper::abort() {
    Critical c;
    if (moving_) halt(MoveResult::Aborted);
}

// ---- Refills ----

bool XyStepper::timer_callback(repeating_timer_t* timer) {
    static_cast<XyStepper*>(timer->user_data)->tick();
    return true;
}

void XyStepper::tick() {
    if (!moving_) return;
    if (!segment_running_) {
        const uint32_t waiting = planner_.waiting();
        if (waiting && (planner_.finished() || waiting >= LookAhead<kAxes>::kWindow ||
                        time_us_64() - first_waiting_us_ >= config::kStartDelayUs)) {
            start_segment();
        } else {
            if (planner_.finished() && !waiting) {
                Critical c;
                finish(stop_requested_ ? stop_reason_ : MoveResult::Complete);
            }
            return;
        }
    }
    const uint32_t budget = clock_hz_ / 1000000 * config::kMaxPlanUs;
    if (prefilling_) {  // plan the first queue before anything goes out
        const uint32_t start = m33_hw->dwt_cyccnt;
        while (planner_.work()) {
            if (m33_hw->dwt_cyccnt - start >= budget) return;  // more next time
        }
        prefilling_ = false;
        start_output();
        return;
    }
    if (!check_output()) return;
    const int64_t now = static_cast<int64_t>(played_cycles());
    planner_.set_played(now);
    plan(now, budget);
}

void XyStepper::start_segment() {
    planner_.start_segment();
    planner_.set_played(0);
    for (Axis& a : axes_) {
        a.head = a.tail = a.dma_words = 0;
        a.committed = 0;
        a.drain_check = a.drained = false;
    }
    segment_running_ = prefilling_ = true;
    ++segments_;
}

// Both state machines start on the same cycle, each with packets already waiting.
void XyStepper::start_output() {
    send(kX, 0);
    send(kY, 0);
    for (const Axis& a : axes_) {
        while (a.head != 0 && pio_sm_is_tx_fifo_empty(a.pio, a.sm)) tight_loop_contents();
    }
    Critical c;
    clear_stall(kX);
    clear_stall(kY);
    start_us_ = time_us_64();
    pio_enable_sm_multi_mask_in_sync(pio0, 0, sm_mask(kX), sm_mask(kY));
}

void XyStepper::plan(int64_t now, uint32_t budget_cycles) {
    send(kX, now);
    send(kY, now);
    const uint32_t start = m33_hw->dwt_cyccnt;
    while (m33_hw->dwt_cyccnt - start < budget_cycles && planner_.work()) {
        send(kX, now);
        send(kY, now);
    }
}

// Moves packets to the word ring until this axis has kCommitUs of motion ahead of
// `now`. They can't be taken back after that.
void XyStepper::send(int i, int64_t now) {
    Axis& a = axes_[i];
    const int64_t limit = now + static_cast<int64_t>(config::kCommitUs) * (clock_hz_ / 1000000);
    bool any = false;
    while (a.committed < limit && kWords - (a.head - a.tail) >= 2) {
        const MultiAxis::Packet* p = planner_.next_to_send(i);
        if (!p) break;
        uint32_t first, second;
        if (p->count) {
            a.dir = p->forward ? 1 : 0;
            first = 1u | a.dir << 1 | (p->count - 1) << 2;
            second = p->period - (i == kX ? kUlnStep : high_delay_ + kStepFixed);
            const int direction = p->forward ? 1 : -1;
            if (!a.turn_count || a.turns[(a.turn_count - 1) % kTurns].direction != direction) {
                a.turns[a.turn_count++ % kTurns] = {a.sent_steps, a.sent_position, direction};
            }
            a.sent_steps += p->count;
            a.sent_position += direction * static_cast<int64_t>(p->count);
        } else {
            first = a.dir << 1;
            second = p->period - (i == kX ? kUlnWait : kStepWait);
        }
        a.words[a.head % kWords] = first;
        a.words[(a.head + 1) % kWords] = second;
        a.committed = p->when + kOverhead + static_cast<int64_t>(p->period) * (p->count ? p->count : 1);
        __dmb();
        a.head = a.head + 2;
        planner_.sent(i);
        any = true;
    }
    if (any && !prefilling_) kick_dma(a);
}

bool XyStepper::all_sent(int i) const {
    const Axis& a = axes_[i];
    return planner_.axis_done(i) && a.head == a.tail && !a.dma_words;
}

// False if output has stopped: halted, or the segment is over.
bool XyStepper::check_output() {
    bool drained = true;
    for (int i = 0; i < 2; ++i) {
        Axis& a = axes_[i];
        if (!all_sent(i)) {
            if (stalled(i)) {  // it ran out, so both must stop now
                halt(MoveResult::Underrun);
                return false;
            }
            drained = false;
        } else if (!a.drained) {
            if (!pio_sm_is_tx_fifo_empty(a.pio, a.sm)) {
                drained = false;
            } else if (!a.drain_check) {
                // Nothing more can arrive, so a new stall means the last packet is done.
                clear_stall(i);
                a.drain_check = true;
                drained = false;
            } else if (stalled(i)) {
                a.drained = true;
            } else {
                drained = false;
            }
        }
    }
    if (!drained) return true;
    Critical c;
    pio_set_sm_multi_mask_enabled(pio0, 0, sm_mask(kX), sm_mask(kY), false);
    elapsed_before_ += time_us_64() - start_us_;
    start_us_ = 0;
    segment_running_ = false;
    for (int i = 0; i < 2; ++i) {
        if (read_count(i) - axes_[i].start_count != axes_[i].sent_steps) {
            planner_.cancel();
            finish(MoveResult::CountMismatch);
            break;
        }
    }
    return false;  // the next tick starts another segment, or finishes
}

// ---- DMA ----

// With interrupts off, or in the DMA interrupt.
void XyStepper::start_dma(Axis& a) {
    const uint32_t available = a.head - a.tail;
    if (a.dma_words || !available) return;
    const uint32_t index = a.tail % kWords;
    const uint32_t n = std::min({available, kMaxDmaWords, kWords - index});
    a.dma_words = n;
    __dmb();  // the words must be in RAM before DMA reads them
    dma_channel_transfer_from_buffer_now(a.dma, &a.words[index], n);
}

void XyStepper::kick_dma(Axis& a) {
    if (a.dma_words) return;
    Critical c;
    start_dma(a);
}

void XyStepper::dma_irq() {
    XyStepper* self = instance_;
    for (Axis& a : self->axes_) {
        if (!dma_irqn_get_channel_status(kDmaIrqIndex, a.dma)) continue;
        dma_irqn_acknowledge_channel(kDmaIrqIndex, a.dma);
        a.tail = a.tail + a.dma_words;
        __dmb();
        a.dma_words = 0;
        self->start_dma(a);
    }
}

// ---- Stopping ----

void XyStepper::halt(MoveResult result) {
    Critical c;
    pio_set_sm_multi_mask_enabled(pio0, 0, sm_mask(kX), sm_mask(kY), false);  // both at once
    for (Axis& a : axes_) {
        dma_irqn_set_channel_enabled(kDmaIrqIndex, a.dma, false);
        dma_channel_abort(a.dma);
        dma_irqn_acknowledge_channel(kDmaIrqIndex, a.dma);
        dma_irqn_set_channel_enabled(kDmaIrqIndex, a.dma, true);
        a.head = a.tail = a.dma_words = 0;
    }
    planner_.cancel();
    prefilling_ = false;
    reset_axis_sm(kX);
    reset_axis_sm(kY);
    finish(result);
    sync_coil_phase();  // it may have stopped between a step and its count
}

// Interrupts must be off.
void XyStepper::finish(MoveResult result) {
    for (int i = 0; i < 2; ++i) position_[i] += progress(i, read_count(i) - axes_[i].start_count);
    // A cut-short pulse may be counted here but missed by the driver.
    if (result != MoveResult::Complete && result != MoveResult::Stopped &&
        result != MoveResult::HostTimeout) {
        position_certain_ = false;
    }
    elapsed_us_ = elapsed_before_ + (start_us_ ? time_us_64() - start_us_ : 0);
    segment_running_ = false;
    start_us_ = 0;
    result_ = result;
    moving_ = false;
    finished_event_ = true;
}

// ---- Counting ----

uint32_t XyStepper::read_count(int i) {
    const Axis& a = axes_[i];
    // Injected instructions borrow a cycle without losing the counter's place.
    pio_sm_exec(a.pio, a.counter_sm, pio_encode_mov(pio_isr, pio_x));
    pio_sm_exec(a.pio, a.counter_sm, pio_encode_push(false, false));
    return ~pio_sm_get_blocking(a.pio, a.counter_sm);
}

// How far an axis has moved since begin_joined(), from the steps counted since then.
int64_t XyStepper::progress(int i, uint32_t steps) const {
    const Axis& a = axes_[i];
    for (uint32_t k = a.turn_count; k > 0 && a.turn_count - k < kTurns; --k) {
        const Turn& turn = a.turns[(k - 1) % kTurns];
        if (steps >= turn.edges) return turn.position + turn.direction * static_cast<int64_t>(steps - turn.edges);
    }
    return 0;
}

bool XyStepper::stalled(int i) const {
    const Axis& a = axes_[i];
    return a.pio->fdebug & (1u << (PIO_FDEBUG_TXSTALL_LSB + a.sm));
}

void XyStepper::clear_stall(int i) {
    const Axis& a = axes_[i];
    a.pio->fdebug = 1u << (PIO_FDEBUG_TXSTALL_LSB + a.sm);
}

uint64_t XyStepper::played_cycles() const {
    return start_us_ ? (time_us_64() - start_us_) * (clock_hz_ / 1000000) : 0;
}

// ---- Status ----

XyStatus XyStepper::status() {
    Critical c;
    XyStatus s{};
    s.enabled = enabled_;
    s.dry_run = dry_run_;
    s.moving = moving_;
    s.position_certain = position_certain_;
    s.joined = moving_;
    for (int i = 0; i < 2; ++i) {
        s.position[i] = position_[i];
        if (moving_ && active_) s.position[i] += progress(i, read_count(i) - axes_[i].start_count);
    }
    s.free_moves = moving_ ? LookAhead<kAxes>::kWindow - planner_.waiting() : 0;
    s.segments = segments_;
    s.late_steps = planner_.late_steps(kX) + planner_.late_steps(kY);
    s.elapsed_us = moving_ ? elapsed_before_ + (start_us_ ? time_us_64() - start_us_ : 0) : elapsed_us_;
    s.result = result_;
    s.coils = (gpio_get_all() >> config::kCoilPin) & ((1u << config::kCoilPins) - 1);
    return s;
}

bool XyStepper::take_finished() {
    Critical c;
    const bool event = finished_event_;
    finished_event_ = false;
    return event;
}
