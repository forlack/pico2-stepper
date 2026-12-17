#include "pio_batch_stepper.hpp"

#include <initializer_list>

#include "config.hpp"
#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/structs/m33.h"
#include "hardware/sync.h"
#include "pico/flash.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"
#include "stepper.pio.h"

namespace {
constexpr uint32_t kPeriodOverhead = 5;  // see stepper.pio
constexpr uint32_t kFastPeriodOverhead = 3;
constexpr uint32_t kPacketOverhead = 3;  // the same for every program except step_joined
constexpr uint32_t kJoinedOverhead = 4;
constexpr uint32_t kUlnPeriodOverhead = 6;  // uln_step: every move
constexpr uint32_t kUlnOverhead = 5;

// dashboard.py uses these sizes for its memory estimate.
static_assert(sizeof(Planner::Mark) == 40 && sizeof(PathPlanner::Mark) == 112);

// Keeps out the other core, and interrupts on this one. The timer and DMA interrupts
// take it too. Never take it twice: that would wait forever.
spin_lock_t* motion_lock;
class MotionLock {
public:
    MotionLock() : state_(spin_lock_blocking(motion_lock)) {}
    ~MotionLock() { spin_unlock(motion_lock, state_); }
    MotionLock(const MotionLock&) = delete;
    MotionLock& operator=(const MotionLock&) = delete;
private:
    uint32_t state_;
};

class CycleTimer {
public:
    explicit CycleTimer(CycleStat& stat) : stat_(stat), start_(m33_hw->dwt_cyccnt) {}
    ~CycleTimer() {
        const uint32_t cycles = m33_hw->dwt_cyccnt - start_;
        ++stat_.count;
        stat_.total += cycles;
        if (cycles > stat_.max) stat_.max = cycles;
    }
    CycleTimer(const CycleTimer&) = delete;
    CycleTimer& operator=(const CycleTimer&) = delete;
private:
    CycleStat& stat_;
    uint32_t start_;
};

void start_cycle_counter() {  // each core has its own
    m33_hw->demcr |= M33_DEMCR_TRCENA_BITS;
    m33_hw->dwt_ctrl |= M33_DWT_CTRL_CYCCNTENA_BITS;
}

// In RAM, so it never waits for flash or changes what is in the flash cache.
void __no_inline_not_in_flash_func(spin_loop)(uint32_t iterations) {
    asm volatile(
        ".p2align 2\n"
        "1: subs %0, %0, #1\n"
        "bne 1b\n"
        : "+l"(iterations) : : "cc");
}

uint32_t us_to_cycles(uint32_t us) { return clock_get_hz(clk_sys) / 1000000 * us; }
}  // namespace

PioBatchStepper* PioBatchStepper::instance_ = nullptr;

PioBatchStepper::PioBatchStepper()
    : clock_hz_(clock_get_hz(clk_sys)),
      high_delay_(us_to_cycles(config::kPulseHighUs) - 2),
      fixed_cycles_(high_delay_ + kPeriodOverhead),
      overhead_(kPacketOverhead),
      planner_(clock_hz_, kPacketOverhead,
               us_to_cycles(config::kPulseHighUs + config::kPulseLowUs)),
      path_(clock_hz_, kJoinedOverhead) {}

void PioBatchStepper::init_pins_safe() {
    // Set each level before turning on its output, so EN never drives low.
    const struct { uint pin; bool level; } pins[] = {
        {config::kEnablePin, true}, {config::kStepPin, false}, {config::kDirPin, false}};
    for (const auto& p : pins) {
        gpio_init(p.pin);
        gpio_put(p.pin, p.level);
        gpio_set_dir(p.pin, GPIO_OUT);
    }
    for (uint pin = config::kCoilPin; pin < config::kCoilPin + config::kCoilPins; ++pin) {
        gpio_init(pin);  // low: ULN2003 coils off
        gpio_set_dir(pin, GPIO_OUT);
    }
}

void PioBatchStepper::init() {
    instance_ = this;
    motion_lock = spin_lock_init(spin_lock_claim_unused(true));
    start_cycle_counter();
    sm_ = pio_claim_unused_sm(pio_, true);  // both drivers use this one, so DMA can stay
    load_a4988();

    dma_ = dma_claim_unused_channel(true);
    dma_channel_config dma = dma_channel_get_default_config(dma_);
    channel_config_set_transfer_data_size(&dma, DMA_SIZE_32);
    channel_config_set_read_increment(&dma, true);
    channel_config_set_write_increment(&dma, false);
    channel_config_set_dreq(&dma, pio_get_dreq(pio_, sm_, true));
    dma_channel_configure(dma_, &dma, &pio_->txf[sm_], nullptr, 0, false);
    irq_set_exclusive_handler(DMA_IRQ_0, dma_irq);
    dma_channel_set_irq0_enabled(dma_, true);
    irq_set_enabled(DMA_IRQ_0, true);

    start_timer();
    static uint32_t core1_stack[1024];
    multicore_launch_core1_with_stack(core1_main, core1_stack, sizeof core1_stack);
}

// ---- drivers: only the chosen one's programs are in PIO ----

// Pins no longer used stay as they are: EN off, STEP, DIR and coils low.
const char* PioBatchStepper::set_driver(const AxisConfig& axis) {
    MotionLock lock;
    if (moving_) return "moving";
    if (enabled_) return "disable the driver first";
    if (uln()) unload_uln();
    else if (driver_ == Driver::A4988) unload_a4988();
    axis_ = axis;
    half_step_ = axis.half;
    driver_ = axis.type == AxisType::A4988 ? Driver::A4988
            : axis.type == AxisType::Uln2003 ? Driver::Uln2003 : Driver::None;
    if (uln()) load_uln();
    else if (driver_ == Driver::A4988) load_a4988();
    return nullptr;
}

// Sets the level before the pin becomes an output, so EN never turns on by accident.
void PioBatchStepper::drive_pin(int pin, bool level) {
    if (pin < 0) return;
    gpio_put(pin, level);
    gpio_set_dir(pin, GPIO_OUT);
    gpio_set_function(pin, GPIO_FUNC_SIO);
}

void PioBatchStepper::set_enable(bool on) {
    if (axis_.enable >= 0) gpio_put(axis_.enable, on != axis_.enable_low);
}

void PioBatchStepper::load_a4988() {
    offset_ = pio_add_program(pio_, &step_batch_program);
    before_offset_ = pio_add_program(pio_, &step_before_program);
    joined_offset_ = pio_add_program(pio_, &step_joined_program);
    fast_offset_ = pio_add_program(pio_, &step_fast_program);
    drive_pin(axis_.enable, axis_.enable_low);  // off
    drive_pin(axis_.step, false);
    drive_pin(axis_.dir, false);
    reset_generator();
    pio_gpio_init(pio_, axis_.step);

    counter_pio_ = pio1;
    counter_sm_ = pio_claim_unused_sm(counter_pio_, true);
    counter_offset_ = pio_add_program(counter_pio_, &edge_counter_program);
    pio_sm_config counter = edge_counter_program_get_default_config(counter_offset_);
    sm_config_set_in_pins(&counter, axis_.step);
    pio_sm_init(counter_pio_, counter_sm_, counter_offset_, &counter);
    pio_sm_exec(counter_pio_, counter_sm_, pio_encode_mov_not(pio_x, pio_null));
    pio_sm_set_enabled(counter_pio_, counter_sm_, true);
}

void PioBatchStepper::unload_a4988() {
    pio_sm_set_enabled(pio_, sm_, false);
    // STEP and DIR become plain low outputs. EN stays high: an A4988 turns on if it floats.
    drive_pin(axis_.step, false);
    drive_pin(axis_.dir, false);
    pio_remove_program(pio_, &step_batch_program, offset_);
    pio_remove_program(pio_, &step_before_program, before_offset_);
    pio_remove_program(pio_, &step_joined_program, joined_offset_);
    pio_remove_program(pio_, &step_fast_program, fast_offset_);
    pio_sm_set_enabled(counter_pio_, counter_sm_, false);
    pio_remove_program(counter_pio_, &edge_counter_program, counter_offset_);
    pio_sm_unclaim(counter_pio_, counter_sm_);
}

void PioBatchStepper::load_uln() {
    set_coils(false);
    uln_offset_ = pio_add_program(pio_, &uln_step_program);
    pio_sm_config c = uln_step_program_get_default_config(uln_offset_);
    sm_config_set_out_pins(&c, axis_.coil, config::kCoilPins);
    sm_config_set_in_shift(&c, true, false, 32);   // right: `in isr, 4` rotates ISR
    sm_config_set_out_shift(&c, true, false, 32);  // the direction bit comes out first
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
    sm_config_set_clkdiv_int_frac(&c, 1, 0);
    pio_sm_init(pio_, sm_, uln_offset_ + uln_step_offset_top, &c);
    pio_sm_set_consecutive_pindirs(pio_, sm_, axis_.coil, config::kCoilPins, true);

    counter_pio_ = pio_;  // IRQ flags only reach state machines on the same PIO
    counter_sm_ = pio_claim_unused_sm(counter_pio_, true);
    counter_offset_ = pio_add_program(counter_pio_, &step_counter_program);
    pio_sm_config counter = step_counter_program_get_default_config(counter_offset_);
    pio_interrupt_clear(pio_, 0);
    pio_sm_init(counter_pio_, counter_sm_, counter_offset_, &counter);
    pio_sm_exec(counter_pio_, counter_sm_, pio_encode_mov_not(pio_x, pio_null));
    pio_sm_set_enabled(counter_pio_, counter_sm_, true);
    sync_coil_phase();  // also starts uln_step
}

void PioBatchStepper::unload_uln() {
    set_coils(false);
    pio_sm_set_enabled(pio_, sm_, false);
    pio_remove_program(pio_, &uln_step_program, uln_offset_);
    pio_sm_set_enabled(counter_pio_, counter_sm_, false);
    pio_remove_program(counter_pio_, &step_counter_program, counter_offset_);
    pio_sm_unclaim(counter_pio_, counter_sm_);
    pio_interrupt_clear(pio_, 0);
}

// IN1-IN4 follow uln_step only while the driver is on. Off, or in dry run, they are
// held low, and uln_step's steps just turn the pattern in ISR.
void PioBatchStepper::set_coils(bool on) {
    for (int pin = axis_.coil; pin < axis_.coil + static_cast<int>(config::kCoilPins); ++pin) {
        if (on) pio_gpio_init(pio_, pin);
        else drive_pin(pin, false);
    }
}

// Only while uln_step is idle. Position p uses pattern p mod 8, so the coils always match
// the counted position: after dry run, a change of half or full step, or an abort that
// stopped between a step and its count.
void PioBatchStepper::sync_coil_phase() {
    const uint32_t pattern = half_step_ ? config::kHalfStepCoils : config::kFullStepCoils;
    const uint32_t shift = 4 * static_cast<uint32_t>(position_ & 7);
    pio_sm_set_enabled(pio_, sm_, false);
    pio_sm_put(pio_, sm_, shift ? pattern >> shift | pattern << (32 - shift) : pattern);
    pio_sm_exec(pio_, sm_, pio_encode_pull(false, true));
    pio_sm_exec(pio_, sm_, pio_encode_mov(pio_isr, pio_osr));
    pio_sm_exec(pio_, sm_, pio_encode_mov(pio_pins, pio_isr));
    pio_sm_set_enabled(pio_, sm_, true);
}

// Interrupts run on the core that sets them up. Core 1 does nothing else.
void PioBatchStepper::core1_main() {
    flash_safe_execute_core_init();  // so saving the config can pause this core
    start_cycle_counter();
    irq_set_exclusive_handler(DMA_IRQ_1, dma_irq);
    irq_set_enabled(DMA_IRQ_1, true);
    alarm_pool_t* pool = alarm_pool_create_with_unused_hardware_alarm(2);
    hard_assert(alarm_pool_add_repeating_timer_us(pool, -config::kRefillPeriodUs,
                                                  core1_timer_callback, instance_,
                                                  &instance_->core1_timer_));
    while (true) __wfi();
}

// DMA_IRQ_0 goes to core 0, and DMA_IRQ_1 goes to core 1.
void PioBatchStepper::route_dma_irq(bool two_cores) {
    dma_channel_set_irq0_enabled(dma_, !two_cores);
    dma_channel_set_irq1_enabled(dma_, two_cores);
}

void PioBatchStepper::start_timer() {
    // A negative period is measured from start to start, so it does not drift.
    hard_assert(add_repeating_timer_us(-config::kRefillPeriodUs, timer_callback, this, &timer_));
}

void PioBatchStepper::reset_generator() {
    pio_sm_set_enabled(pio_, sm_, false);
    if (uln()) {  // keep ISR: it holds where the coils are
        pio_sm_clear_fifos(pio_, sm_);
        pio_sm_exec(pio_, sm_, pio_encode_jmp(uln_offset_ + uln_step_offset_top));
        pio_sm_set_enabled(pio_, sm_, true);
        return;
    }
    pio_sm_set_pins_with_mask(pio_, sm_, 0, 1u << axis_.step);
    pio_sm_set_consecutive_pindirs(pio_, sm_, axis_.step, 1, true);

    uint offset = offset_;
    pio_sm_config c;
    switch (program_) {
        case PulseProgram::WaitBefore:
            offset = before_offset_;
            c = step_before_program_get_default_config(offset);
            break;
        case PulseProgram::Joined: {
            offset = joined_offset_;
            c = step_joined_program_get_default_config(offset);
            sm_config_set_out_pins(&c, axis_.dir, 1);
            // Keep DIR as it is now, until the first packet sets it.
            const uint32_t dir = 1u << axis_.dir;
            pio_sm_set_pins_with_mask(pio_, sm_, gpio_get(axis_.dir) ? dir : 0, dir);
            pio_sm_set_consecutive_pindirs(pio_, sm_, axis_.dir, 1, true);
            break;
        }
        case PulseProgram::Fast:
            offset = fast_offset_;
            c = step_fast_program_get_default_config(offset);
            break;
        default:
            c = step_batch_program_get_default_config(offset);
    }
    sm_config_set_sideset_pins(&c, axis_.step);
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
    sm_config_set_clkdiv_int_frac(&c, 1, 0);
    pio_sm_init(pio_, sm_, offset, &c);

    // Restarting clears ISR (which step_fast does not use), so load the pulse width afterwards.
    pio_sm_put(pio_, sm_, high_delay_);
    pio_sm_exec(pio_, sm_, pio_encode_pull(false, true));
    pio_sm_exec(pio_, sm_, pio_encode_mov(pio_isr, pio_osr));
    pio_sm_set_enabled(pio_, sm_, true);
}

// Called for every move, so benchmark pulses never carry over to a normal one.
void PioBatchStepper::configure_pulses(const BenchPulse& bench, PulseProgram program) {
    if (uln()) {  // one program for every move, and no benchmarks
        planner_.set_min_period(us_to_cycles(config::kPulseHighUs + config::kPulseLowUs));
        planner_.set_overhead(kUlnOverhead);
        path_.set_overhead(kUlnOverhead);
        overhead_ = kUlnOverhead;
        fixed_cycles_ = kUlnPeriodOverhead;
        return;
    }
    planner_.set_overhead(kPacketOverhead);
    path_.set_overhead(kJoinedOverhead);
    const uint32_t high = bench.period ? bench.period / 2 : us_to_cycles(config::kPulseHighUs);
    const uint32_t high_delay = bench.fast ? 0 : high - 2;
    planner_.set_min_period(bench.period ? bench.period
                            : us_to_cycles(config::kPulseHighUs + config::kPulseLowUs));
    if (program_ != program || high_delay_ != high_delay) {
        program_ = program;
        high_delay_ = high_delay;
        reset_generator();
    }
    overhead_ = program == PulseProgram::Joined ? kJoinedOverhead : kPacketOverhead;
    fixed_cycles_ = bench.fast ? kFastPeriodOverhead : high_delay + kPeriodOverhead;
    gpio_set_slew_rate(axis_.step, bench.fast_pad ? GPIO_SLEW_RATE_FAST : GPIO_SLEW_RATE_SLOW);
    gpio_set_drive_strength(axis_.step, bench.fast_pad ? GPIO_DRIVE_STRENGTH_12MA
                                                             : GPIO_DRIVE_STRENGTH_4MA);
}

const char* PioBatchStepper::enable() {
    if (driver_ == Driver::None) return "no driver";
    if (dry_run_) return "dry run is on";
    if (!enabled_ && uln()) {
        MotionLock lock;
        if (moving_) return "moving";
        sync_coil_phase();
        set_coils(true);
        enabled_ = true;
    } else if (!enabled_) {
        set_enable(true);
        sleep_us(config::kEnableDelayUs);
        enabled_ = true;
    }
    return nullptr;
}

const char* PioBatchStepper::disable() {
    MotionLock lock;
    if (moving_) return "moving: use stop or abort first";
    if (uln()) {
        set_coils(false);  // the gearbox holds the shaft, so the position stays certain
    } else {
        set_enable(false);
        if (enabled_) position_certain_ = false;  // the shaft can now turn freely
    }
    enabled_ = false;
    return nullptr;
}

const char* PioBatchStepper::set_dry_run(bool on) {
    MotionLock lock;
    if (moving_) return "moving";
    if (on && enabled_) return "disable the driver first";
    // Dry-run pulses do not move the motor, so go back to the position from before
    // them. It is still uncertain, because the driver had to be off.
    if (on != dry_run_) {
        if (on) position_before_dry_ = position_;
        else position_ = position_before_dry_;
        position_certain_ = false;
    }
    dry_run_ = on;
    return nullptr;
}

const char* PioBatchStepper::move(int32_t steps, const MotionParams& params, uint32_t queue_us,
                                  const BenchPulse& bench) {
    {
        MotionLock lock;
        if (driver_ == Driver::None) return "no driver";
        if (moving_) return "already moving";
        if (!enabled_ && !dry_run_) return "driver disabled: send enable, or dry on";
    }
    if (steps == 0) return "steps must not be 0";
    const bool benchmark = bench.period || bench.fast || bench.fast_pad || params.max_batch_steps;
    if (benchmark && !dry_run_) return "benchmark options need dry on (or set batch_steps 0)";
    if ((bench.fast || bench.fast_pad) && !bench.period) return "benchmark period is missing";
    if (bench.period && bench.period < (bench.fast ? kFastPeriodOverhead : kPeriodOverhead)) {
        return "period is too short";
    }

    if (uln() && benchmark) return "benchmarks need the A4988 driver";
    if (uln() && !params.merged) return "the ULN2003 needs A2 packing: set a2 1";

    MotionParams plan = params;
    if (benchmark) plan.merged = false;  // the benchmarks measure the normal packing

    // PIO is idle here, so no queued step can see the new direction.
    direction_ = steps > 0 ? 1 : -1;
    if (!uln()) {  // ULN2003 packets carry the direction
        gpio_put(axis_.dir, steps > 0);
        busy_wait_us_32(config::kDirSetupUs);
    }

    MotionLock lock;
    joined_ = segment_running_ = prefilling_ = false;
    two_cores_ = false;
    route_dma_irq(false);
    configure_pulses(bench, bench.fast ? PulseProgram::Fast
                            : plan.merged ? PulseProgram::WaitBefore : PulseProgram::WaitAfter);
    profile_ = {};
    head_ = tail_ = dma_packets_ = 0;
    queued_cycles_ = committed_cycles_ = 0;
    merged_ = plan.merged;
    start_us_ = 0;  // not started
    queue_target_cycles_ = static_cast<uint64_t>(clock_hz_ / 1000000) * queue_us;
    stop_requested_ = stall_armed_ = drain_check_ = finished_event_ = false;
    result_ = MoveResult::None;
    emitted_ = planned_packets_ = segments_ = 0;
    elapsed_us_ = planned_before_ = elapsed_before_ = 0;
    start_edges_ = read_edges();
    planner_.begin(steps > 0 ? static_cast<uint32_t>(steps) : 0u - static_cast<uint32_t>(steps),
                   plan);
    moving_ = true;
    fill(UINT32_MAX);
    return nullptr;
}

const char* PioBatchStepper::zero() {
    MotionLock lock;
    if (moving_) return "moving";
    position_ = 0;
    position_certain_ = true;
    return nullptr;
}

const char* PioBatchStepper::begin_joined(double accel, double limit_us, uint32_t queue_us,
                                          bool two_cores) {
    MotionLock lock;
    if (driver_ == Driver::None) return "no driver";
    if (moving_) return "already moving";
    if (!enabled_ && !dry_run_) return "driver disabled: send enable, or dry on";
    two_cores_ = two_cores;
    route_dma_irq(two_cores);
    configure_pulses({}, PulseProgram::Joined);
    if (!uln()) gpio_set_function(axis_.dir, GPIO_FUNC_PIO0);  // see release_dir()
    profile_ = {};
    head_ = tail_ = dma_packets_ = 0;
    queued_cycles_ = committed_cycles_ = 0;
    queue_target_cycles_ = static_cast<uint64_t>(clock_hz_ / 1000000) *
                           (queue_us > config::kMinJoinedQueueUs ? queue_us : config::kMinJoinedQueueUs);
    merged_ = segment_running_ = prefilling_ = false;
    stop_requested_ = stall_armed_ = drain_check_ = finished_event_ = false;
    result_ = MoveResult::None;
    emitted_ = planned_packets_ = segments_ = 0;
    start_us_ = elapsed_us_ = 0;
    planned_before_ = elapsed_before_ = 0;
    turn_count_ = sent_steps_ = 0;
    sent_position_ = 0;
    start_edges_ = read_edges();
    path_.begin(accel, limit_us, us_to_cycles(config::kPulseHighUs + config::kPulseLowUs),
                two_cores);
    joined_ = moving_ = true;
    return nullptr;
}

const char* PioBatchStepper::add_joined(const JoinedMove* moves, uint32_t count) {
    MotionLock lock;
    if (!moving_ || !joined_) return "joined moves have not been started";
    if (path_.finished()) return "joined moves are ending";
    if (count > path_.free_moves()) return "queue full";
    for (uint32_t i = 0; i < count; ++i) {
        if (moves[i].steps == 0 || moves[i].steps > PathPlanner::kMaxSteps ||
            moves[i].steps < -PathPlanner::kMaxSteps || !(moves[i].speed > 0)) {
            return "bad joined move";
        }
    }
    if (!path_.waiting()) first_waiting_us_ = time_us_64();
    for (uint32_t i = 0; i < count; ++i) path_.add(moves[i].steps, moves[i].speed);
    return nullptr;
}

const char* PioBatchStepper::end_joined() {
    MotionLock lock;
    if (!moving_ || !joined_) return "joined moves have not been started";
    path_.finish();
    return nullptr;
}

bool PioBatchStepper::joined_active() {
    MotionLock lock;
    return moving_ && joined_;
}

// Single moves set DIR from the CPU, so take it back from PIO as soon as joined moves
// end, at the same level. Doing it later could undo the direction of the next move.
void PioBatchStepper::release_dir() {
    gpio_put(axis_.dir, gpio_get(axis_.dir));
    gpio_set_function(axis_.dir, GPIO_FUNC_SIO);
}

void PioBatchStepper::stop(MoveResult reason) {
    MotionLock lock;
    if (!moving_ || stop_requested_) return;
    if (joined_) {
        stop_requested_ = true;
        stop_reason_ = reason;
        if (!segment_running_) {
            path_.cancel();  // at rest. The next tick finishes
            return;
        }
        const uint32_t first = tail_ + dma_packets_;
        const PathPlanner::Mark mark = first != head_ ? joined_marks_[first % kRingSize] : path_.mark();
        remove_unsent(first);
        path_.stop(mark);
        return;
    }
    if (merged_) take_back_unsent();
    if (planner_.done()) return;
    stop_requested_ = true;
    planner_.decelerate_to_stop();
    // The next refill plans the ramp down. DMA and PIO already have enough until then.
}

// Interrupts must be off. DMA never reads past dma_packets_, so the rest can go.
void PioBatchStepper::take_back_unsent() {
    const uint32_t first = tail_ + dma_packets_;
    if (first == head_) return;
    planner_.rewind(marks_[first % kRingSize]);
    remove_unsent(first);
}

void PioBatchStepper::remove_unsent(uint32_t first) {
    while (head_ != first) {
        --head_;
        --planned_packets_;
        queued_cycles_ -= packet_cycles(ring_[head_ % kRingSize]);
    }
}

void PioBatchStepper::abort() {
    MotionLock lock;
    if (moving_) halt(MoveResult::Aborted);
}

bool PioBatchStepper::timer_callback(repeating_timer_t* timer) {
    auto* self = static_cast<PioBatchStepper*>(timer->user_data);
    if (self->two_cores_) {  // core 1 does the refills
        self->feed_look_ahead();
    } else {
        MotionLock lock;
        self->tick();
    }
    return true;
}

bool PioBatchStepper::core1_timer_callback(repeating_timer_t* timer) {
    auto* self = static_cast<PioBatchStepper*>(timer->user_data);
    MotionLock lock;
    if (self->two_cores_) self->tick();
    return true;
}

// Core 0, with two cores. Doesn't take the lock, so core 1 can pack meanwhile. Commands
// turn off interrupts on this core with the lock, so they can't run in the middle.
void PioBatchStepper::feed_look_ahead() {
    const uint32_t start = m33_hw->dwt_cyccnt, budget = us_to_cycles(config::kMaxPlanUs);
    bool fed = false;
    while (m33_hw->dwt_cyccnt - start < budget && path_.feed_ahead()) fed = true;
    if (!fed) return;
    const uint32_t cycles = m33_hw->dwt_cyccnt - start;
    ++profile_.feed.count;
    profile_.feed.total += cycles;
    if (cycles > profile_.feed.max) profile_.feed.max = cycles;
}

void PioBatchStepper::tick() {
    if (!moving_) return;
    CycleTimer timer(profile_.tick);
    if (joined_) {
        tick_joined();
        return;
    }
    switch (check_output(planner_.done() && head_ == tail_)) {
        case Output::Running:
            fill(merged_ ? us_to_cycles(config::kMaxPlanUs) : UINT32_MAX);
            break;
        case Output::Drained: {
            const uint32_t edges = read_edges() - start_edges_;
            finish(edges != planner_.planned_steps() ? MoveResult::CountMismatch
                   : stop_requested_ ? MoveResult::Stopped : MoveResult::Complete);
            break;
        }
        default:
            break;
    }
}

// all_sent: there are no more packets to plan, and DMA has sent them all.
PioBatchStepper::Output PioBatchStepper::check_output(bool all_sent) {
    if (!stall_armed_) {
        // TXSTALL is still set from being idle. Clear it once data is flowing.
        if (all_sent || !pio_sm_is_tx_fifo_empty(pio_, sm_)) {
            clear_stall();
            stall_armed_ = true;
        }
    } else if (!all_sent && stalled()) {
        halt(MoveResult::Underrun);
        return Output::Failed;
    }
    if (!all_sent) return Output::Running;
    if (pio_sm_is_tx_fifo_empty(pio_, sm_)) {
        if (!drain_check_) {
            // Nothing more can arrive, so a new stall means the last low
            // period has finished.
            clear_stall();
            drain_check_ = true;
        } else if (stalled()) {
            return Output::Drained;
        }
    }
    return Output::Ending;
}

void PioBatchStepper::tick_joined() {
    if (!segment_running_) {
        if (path_.waiting() && (path_.finished() || path_.free_moves() == 0 ||
                                time_us_64() - first_waiting_us_ >= config::kStartDelayUs)) {
            start_segment();
        } else {
            if (path_.finished() && !path_.waiting()) {
                finish(stop_requested_ ? stop_reason_ : MoveResult::Complete);
            }
            return;
        }
    }
    const uint32_t budget = us_to_cycles(config::kMaxPlanUs);
    if (prefilling_) {
        fill_joined(budget);
        if (path_.segment_active() && head_ - tail_ < kRingSize &&
            path_.segment_cycles() < queue_target_cycles_) {
            return;
        }
        prefilling_ = false;
        start_dma();
        return;
    }
    switch (check_output(!path_.segment_active() && head_ == tail_)) {
        case Output::Running:
            fill_joined(budget);
            break;
        case Output::Drained:
            planned_before_ += path_.segment_cycles();
            if (start_us_) elapsed_before_ += time_us_64() - start_us_;
            segment_running_ = false;
            start_us_ = 0;
            if (read_edges() - start_edges_ != static_cast<uint32_t>(path_.planned_steps())) {
                path_.cancel();
                finish(MoveResult::CountMismatch);
            }
            break;  // the next tick starts another segment, or finishes
        default:
            break;
    }
}

// Output must be idle, with every packet sent.
void PioBatchStepper::start_segment() {
    path_.start_segment();
    committed_cycles_ = 0;
    start_us_ = 0;
    stall_armed_ = drain_check_ = false;
    segment_running_ = prefilling_ = true;
    ++segments_;
}

void PioBatchStepper::fill_joined(uint32_t max_cycles) {
    const uint32_t start = m33_hw->dwt_cyccnt;
    while (path_.segment_active() && head_ - tail_ < kRingSize &&
           path_.segment_cycles() < played_cycles() + queue_target_cycles_ &&
           m33_hw->dwt_cyccnt - start < max_cycles) {
        if (two_cores_ && !path_.can_pack()) {
            if (path_.segment_active() && !prefilling_) ++profile_.waits;
            break;
        }
        if (!two_cores_ && path_.needs_feed()) {
            path_.feed_one();
        } else {
            CycleTimer timer(profile_.plan);
            Packet packet;
            bool forward;
            joined_marks_[head_ % kRingSize] = path_.mark(!two_cores_);
            if (!path_.next(packet, forward)) break;
            Words& w = ring_[head_ % kRingSize];
            w = {(packet.count - 1) << 1 | (forward ? 1u : 0u), packet.period_cycles - fixed_cycles_};
            queued_cycles_ += packet_cycles(w);
            ++head_;
            ++planned_packets_;
        }
        service_dma();  // see fill()
        start_dma();
    }
    start_dma();
}

void PioBatchStepper::fill(uint32_t max_cycles) {
    const uint32_t start = m33_hw->dwt_cyccnt;
    Packet packet;
    // Always keep a full DMA block ready, even when packets are long.
    while (head_ - tail_ < kRingSize &&
           (queued_cycles_ < queue_target_cycles_ || head_ - tail_ < kMaxDmaPackets) &&
           !planner_.done() && m33_hw->dwt_cyccnt - start < max_cycles) {
        if (merged_) marks_[head_ % kRingSize] = planner_.mark();
        {
            CycleTimer timer(profile_.plan);
            planner_.next(packet);
        }
        Words& w = ring_[head_ % kRingSize];
        w = {uln() ? (packet.count - 1) << 1 | (direction_ > 0 ? 1u : 0u) : packet.count - 1,
             packet.period_cycles - fixed_cycles_};
        queued_cycles_ += packet_cycles(w);
        ++head_;
        ++planned_packets_;
        // The DMA interrupt can't interrupt a refill, and would even wait for several
        // in a row. Do its work here too, so output never waits for planning.
        if (merged_) {
            service_dma();
            start_dma();
        }
    }
    start_dma();
}

// A2: true if less than kCommitUs of motion is left in DMA and PIO.
bool PioBatchStepper::can_commit() const {
    return committed_cycles_ < played_cycles() + uint64_t(config::kCommitUs) * (clock_hz_ / 1000000);
}

uint64_t PioBatchStepper::played_cycles() const {
    return start_us_ ? (time_us_64() - start_us_) * (clock_hz_ / 1000000) : 0;
}

void PioBatchStepper::start_dma() {
    if (dma_packets_ != 0 || head_ == tail_ || prefilling_) return;
    const uint32_t index = tail_ % kRingSize;
    uint32_t n = head_ - tail_;
    if (n > kMaxDmaPackets) n = kMaxDmaPackets;
    if (n > kRingSize - index) n = kRingSize - index;
    if (merged_ || joined_) {  // send only as many as needed. A later refill sends the rest
        uint32_t ready = 0;
        while (ready < n && can_commit()) {
            committed_cycles_ += packet_cycles(ring_[index + ready]);
            if (joined_) log_direction(ring_[index + ready]);
            ++ready;
        }
        if (!ready) return;
        n = ready;
    }
    dma_packets_ = n;
    __dmb();  // packets must be in RAM before DMA reads them
    dma_channel_transfer_from_buffer_now(dma_, &ring_[index], n * 2);
    // Output starts now. A2 may still be planning the rest of its first queue.
    if (!start_us_) start_us_ = time_us_64();
}

void PioBatchStepper::dma_irq() {
    MotionLock lock;
    if (instance_) instance_->service_dma();
}

void PioBatchStepper::service_dma() {
    const uint irq = two_cores_ ? 1 : 0;
    if (!dma_irqn_get_channel_status(irq, dma_)) return;  // fill() may have done it already
    CycleTimer timer(profile_.dma);
    dma_irqn_acknowledge_channel(irq, dma_);
    on_dma_done();
}

void PioBatchStepper::on_dma_done() {
    for (; dma_packets_ > 0; --dma_packets_, ++tail_) {
        queued_cycles_ -= packet_cycles(ring_[tail_ % kRingSize]);
    }
    if (moving_) start_dma();
}

uint32_t PioBatchStepper::packet_cycles(const Words& w) const {
    const uint32_t count = (packed_dir() ? w.count_minus_1 >> 1 : w.count_minus_1) + 1;
    return count * (w.low_delay + fixed_cycles_) + overhead_;
}

void PioBatchStepper::log_direction(const Words& w) {
    const int direction = w.count_minus_1 & 1 ? 1 : -1;
    const uint32_t count = (w.count_minus_1 >> 1) + 1;
    if (!turn_count_ || turns_[(turn_count_ - 1) % kTurns].direction != direction) {
        turns_[turn_count_++ % kTurns] = {sent_steps_, sent_position_, direction};
    }
    sent_steps_ += count;
    sent_position_ += direction * static_cast<int64_t>(count);
}

// How far the motor has moved since the start, from the edges counted since then.
int64_t PioBatchStepper::progress(uint32_t edges) const {
    if (!joined_) return static_cast<int64_t>(direction_) * edges;
    for (uint32_t i = turn_count_; i > 0 && turn_count_ - i < kTurns; --i) {
        const Turn& turn = turns_[(i - 1) % kTurns];
        if (edges >= turn.edges) {
            return turn.position + turn.direction * static_cast<int64_t>(edges - turn.edges);
        }
    }
    return 0;
}

void PioBatchStepper::halt(MoveResult result) {
    pio_sm_set_enabled(pio_, sm_, false);  // stop pulses before anything else
    dma_channel_cleanup(dma_);             // also turns off the channel's IRQ
    // cleanup() clears the enable bit, and the next transfer needs it.
    hw_set_bits(&dma_hw->ch[dma_].al1_ctrl, DMA_CH0_CTRL_TRIG_EN_BITS);
    // An old interrupt may still be waiting on either core. service_dma() ignores it.
    dma_channel_acknowledge_irq0(dma_);
    dma_channel_acknowledge_irq1(dma_);
    route_dma_irq(two_cores_);
    planner_.cancel();
    path_.cancel();
    prefilling_ = false;
    head_ = tail_ = dma_packets_ = 0;
    queued_cycles_ = 0;
    reset_generator();
    finish(result);
    if (uln()) sync_coil_phase();  // it may have stopped between a step and its count
}

void PioBatchStepper::finish(MoveResult result) {
    emitted_ = read_edges() - start_edges_;
    position_ += progress(emitted_);
    // A cut-short pulse may be counted here but missed by the driver.
    if (result != MoveResult::Complete && result != MoveResult::Stopped &&
        result != MoveResult::HostTimeout) {
        position_certain_ = false;
    }
    elapsed_us_ = elapsed_before_ + (start_us_ ? time_us_64() - start_us_ : 0);
    if (joined_) {
        if (segment_running_) planned_before_ += path_.segment_cycles();
        segment_running_ = false;
        if (!uln()) release_dir();
    }
    result_ = result;
    moving_ = false;
    finished_event_ = true;
}

void PioBatchStepper::clear_stall() {
    pio_->fdebug = 1u << (PIO_FDEBUG_TXSTALL_LSB + sm_);
}

bool PioBatchStepper::stalled() const {
    return pio_->fdebug & (1u << (PIO_FDEBUG_TXSTALL_LSB + sm_));
}

uint32_t PioBatchStepper::read_edges() {
    // Injected instructions borrow a cycle without losing the counter's place.
    pio_sm_exec(counter_pio_, counter_sm_, pio_encode_mov(pio_isr, pio_x));
    pio_sm_exec(counter_pio_, counter_sm_, pio_encode_push(false, false));
    return ~pio_sm_get_blocking(counter_pio_, counter_sm_);
}

StepperStatus PioBatchStepper::status() {
    MotionLock lock;
    const uint32_t emitted = moving_ ? read_edges() - start_edges_ : emitted_;
    const uint64_t planned = joined_ ? planned_before_ + (segment_running_ ? path_.segment_cycles() : 0)
                                     : planner_.planned_cycles();
    const bool joined = moving_ && joined_;
    return {enabled_, dry_run_, moving_, position_certain_,
            position_ + (moving_ ? progress(emitted) : 0),
            !moving_ ? 0.0 : joined_ ? path_.speed() : planner_.speed(),
            joined_ ? static_cast<uint32_t>(path_.planned_steps()) : planner_.planned_steps(), emitted,
            planned / (clock_hz_ / 1000000),
            moving_ ? elapsed_before_ + (start_us_ ? time_us_64() - start_us_ : 0) : elapsed_us_,
            head_ - tail_, planned_packets_,
            joined_ ? path_.late_steps() : planner_.late_steps(),
            joined, joined ? path_.free_moves() : 0, segments_,
            axis_.dir >= 0 && gpio_get(axis_.dir), two_cores_ ? 2u : 1u, result_,
            uln() ? (gpio_get_all() >> axis_.coil) & ((1u << config::kCoilPins) - 1) : 0u};
}

const char* PioBatchStepper::spin(uint32_t iterations, bool timer_off, SpinResult& out) {
    const StepperStatus before = status();
    if (!before.dry_run) return "spin needs dry on";
    if (timer_off && before.moving) return "moving";
    if (timer_off) cancel_repeating_timer(&timer_);
    const uint64_t start = time_us_64();
    spin_loop(iterations);
    out.elapsed_us = time_us_64() - start;
    if (timer_off) start_timer();
    out.moving_start = before.moving;
    out.moving_end = status().moving;
    return nullptr;
}

Profile PioBatchStepper::profile() {
    MotionLock lock;
    return profile_;
}

bool PioBatchStepper::take_finished() {
    MotionLock lock;
    const bool event = finished_event_;
    finished_event_ = false;
    return event;
}
