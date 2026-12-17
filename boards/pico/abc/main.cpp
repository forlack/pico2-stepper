// A/A2/B/C/D step generation benchmark. SEPARATE from the motor firmware.
// EN is held high (driver off) and there is no command that can change it.
//
// One core: core 0 does everything. Two cores (A and A2 only): core 0 does
// look-ahead, and core 1 does packing, refills and the DMA interrupt.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "abc.pio.h"
#include "config.hpp"
#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/exception.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/pio.h"
#include "hardware/structs/m33.h"
#include "hardware/structs/systick.h"
#include "hardware/structs/timer.h"
#include "hardware/sync.h"
#include "motion.hpp"
#include "pico/multicore.h"
#include "pico/stdlib.h"

namespace {
constexpr uint32_t kNormalHigh = 450;        // 3 us pulse at 150 MHz
constexpr uint32_t kNormalGap = 900;
constexpr uint32_t kOverheadA = 4;
constexpr uint32_t kMaxMoves = 4096;
constexpr uint32_t kMaxRingWords = 16384;    // A and C: 64 KB, but 16 KB unless changed
constexpr uint32_t kRingRuns = 512;          // B: 16 KB
constexpr uint32_t kRingInts = 1024;         // D: 12 KB, shares B's memory
constexpr uint32_t kMaxDmaWords = 64;
constexpr uint32_t kCapture = 40000;         // edges whose times are recorded
constexpr uint32_t kLateLimit = 5 * 150;     // B fails if a step is over 5 us late
constexpr uint32_t kNear = 100;              // B waits in the interrupt if this close
static_assert(sizeof(StepRun) == 32 && sizeof(IntPacket) == 12);

enum class End : uint32_t { None, Complete, Underrun, Late, Aborted };
const char* mode_name();
const char* end_name(End e) {
    switch (e) {
        case End::None: return "none";
        case End::Complete: return "complete";
        case End::Underrun: return "underrun";
        case End::Late: return "late";
        case End::Aborted: return "aborted";
    }
    return "?";
}

Move moves[kMaxMoves];
uint32_t move_count = 0;
MotionConfig config_;
double buffer_cycles = 20e-3 * 150e6;
uint32_t high_delay = kNormalHigh - 2;
uint32_t fixed_cycles = kNormalHigh + 3;     // the same for A and C
uint32_t ring_words = 4096;                  // power of two
bool fast_pulse = false;                     // B: skip the DIR setup time

Packer live, check;
MotionSource ideal;

// One producer (the refill timer, low priority) and one consumer (the DMA or
// step interrupt, highest priority). Each index has only one writer.
uint32_t ring[kMaxRingWords];
static union {
    StepRun runs[kRingRuns];
    IntPacket ints[kRingInts];
    Span spans[SpanQueue::kSize];  // A and A2 on two cores
};
volatile uint32_t head, tail;
volatile uint32_t dma_words;
bool two_cores;
SpanQueue span_queue;
MotionSource& look_ahead = ideal;  // two cores: free until the run has ended
repeating_timer_t feed_timer;
uint32_t starved;                  // refills that had to wait for look-ahead
enum class Core1 : uint32_t { Idle, Start, Spin, Running, Done };
std::atomic<Core1> core1{Core1::Idle};
alarm_pool_t* core1_alarms;
uint32_t core1_iterations;
uint64_t core1_spin_us;
bool core1_spin_valid;
volatile bool producer_done, running;
volatile End ended;
char mode;  // A, 2 (A2), B, C or D
__force_inline bool linear() { return mode == 'A' || mode == '2'; }  // evenly spaced
__force_inline bool by_irq() { return mode == 'B' || mode == 'D'; }  // one CPU step at a time
uint32_t ring_high_water;

uint32_t capture[kCapture];
const PIO out_pio = pio0, in_pio = pio1;
uint sm, capture_sm, counter_sm;
uint offset_a, offset_b, offset_b_fast, offset_c, capture_offset, counter_offset;
int dma, capture_dma;
repeating_timer_t refill_timer;

uint64_t start_time;       // TIMER1 cycles at schedule time 0
double scheduled_end;      // schedule time of the newest queued step
double min_buffer;         // least motion queued at any refill, in cycles
bool drain_check;

// C: the run being turned into delays
StepRun run_c;
uint32_t left_c, previous_c;

// B: used only by the step interrupt once running
StepRun run_b;
uint32_t left_b, due_b, base_b;
volatile uint32_t max_late, steps_b;

// D: used only by its step interrupt once running
uint32_t due_d, interval_d, left_d, dir_d;
int32_t add_d;

struct Stat { volatile uint32_t count, max; volatile uint64_t total; };
Stat isr_stat, refill_stat, feed_stat;

inline uint32_t cycles() { return m33_hw->dwt_cyccnt; }
__force_inline void add_stat(Stat& s, uint32_t c) {
    s.count = s.count + 1;
    s.total = s.total + c;
    if (c > s.max) s.max = c;
}

uint64_t timer_now() {
    for (;;) {
        const uint32_t high = timer1_hw->timerawh;
        const uint32_t low = timer1_hw->timerawl;
        if (timer1_hw->timerawh == high) return uint64_t(high) << 32 | low;
    }
}

__force_inline bool tx_stalled() {
    return out_pio->fdebug & (1u << (PIO_FDEBUG_TXSTALL_LSB + sm));
}
__force_inline void clear_stall() { out_pio->fdebug = 1u << (PIO_FDEBUG_TXSTALL_LSB + sm); }

// Records the time here, because the main loop may be busy when motion ends.
volatile uint64_t end_time;
__force_inline void set_ended(End reason) {
    end_time = timer_now();
    __compiler_memory_barrier();
    ended = reason;
}

__force_inline void stop_output(End reason) {
    if (ended == End::None) {
        out_pio->ctrl = out_pio->ctrl & ~(1u << sm);  // stop pulses straight away
        timer1_hw->armed = 1;
        systick_hw->csr = 0;
        set_ended(reason);
    }
}

// ---- A and C: DMA ----

// Runs in the DMA interrupt, or with interrupts off.
void __not_in_flash_func(start_dma)() {
    const uint32_t available = head - tail;
    if (dma_words || !available || ended != End::None) return;
    const uint32_t index = tail & (ring_words - 1);
    uint32_t n = available;
    if (n > kMaxDmaWords) n = kMaxDmaWords;
    if (n > ring_words - index) n = ring_words - index;
    dma_words = n;
    __dmb();
    dma_hw->ch[dma].transfer_count = n;
    dma_hw->ch[dma].al3_read_addr_trig = reinterpret_cast<uintptr_t>(&ring[index]);
}

void __not_in_flash_func(dma_isr)() {
    const uint32_t start = cycles();
    if (two_cores) dma_hw->ints1 = 1u << dma;
    else dma_hw->ints0 = 1u << dma;
    // The last word has only just gone in, so a stall now means it ran dry earlier.
    if (running && tx_stalled()) stop_output(End::Underrun);
    tail = tail + dma_words;
    dma_words = 0;
    start_dma();
    add_stat(isr_stat, cycles() - start);
}

// ---- B: one alarm per step ----

void __not_in_flash_func(step_isr)() {
    const uint32_t start = cycles();
    timer1_hw->intr = 1;
    while (ended == End::None) {
        uint32_t now;
        while (int32_t((now = timer1_hw->timerawl) - due_b) < 0) {}
        const uint32_t late = now - due_b;
        if (late > max_late) max_late = late;
        if (late > kLateLimit) {
            stop_output(End::Late);
            break;
        }
        out_pio->txf[sm] = run_b.dir;
        steps_b = steps_b + 1;

        if (--left_b) {
            run_b.time += run_b.gap;
            run_b.gap += run_b.add;
        } else {
            if (head == tail) {
                // Let the last pulse finish. Nothing else is queued.
                set_ended(producer_done ? End::Complete : End::Underrun);
                break;
            }
            __dmb();
            run_b = runs[tail % kRingRuns];
            tail = tail + 1;
            left_b = run_b.count;
        }
        due_b = base_b + uint32_t(run_b.time >> 32);
        if (int32_t(due_b - timer1_hw->timerawl) <= int32_t(kNear)) continue;
        timer1_hw->alarm[0] = due_b;
        if (int32_t(due_b - timer1_hw->timerawl) > 0) break;
        // The time passed while setting the alarm, which would otherwise be
        // missed until the timer wraps. Handle the step now, and only once.
        timer1_hw->armed = 1;
        timer1_hw->intr = 1;
    }
    add_stat(isr_stat, cycles() - start);
}

// ---- D: a leaner step interrupt, like Klipper's ----
// Reads time from CYCCNT and interrupts with SysTick, which are both inside the CPU
// core. 32-bit math and no statistics. Every deadline is still absolute, so errors
// in SysTick's relative waits never add up.

__force_inline void arm_systick(uint32_t wait) {
    // SysTick only has 24 bits. After a longer wait, the interrupt just sets it again.
    if (wait > 0xfffff0) wait = 0xfffff0;
    systick_hw->rvr = wait;
    systick_hw->cvr = 0;
}

void __not_in_flash_func(step_isr_d)() {
    uint32_t due = due_d, interval = interval_d, left = left_d;
    int32_t add = add_d;
    while (ended == End::None) {
        const int32_t wait = int32_t(due - cycles());
        if (wait > int32_t(kNear)) {
            arm_systick(uint32_t(wait));
            break;
        }
        uint32_t now;
        while (int32_t((now = cycles()) - due) < 0) {}
        if (now - due > kLateLimit) {
            stop_output(End::Late);
            break;
        }
        out_pio->txf[sm] = dir_d;
        if (--left == 0) {
            if (head == tail) {
                systick_hw->csr = 0;
                set_ended(producer_done ? End::Complete : End::Underrun);
                break;
            }
            __dmb();
            const IntPacket& p = ints[tail % kRingInts];
            interval = p.interval;
            add = p.add;
            left = p.count;
            dir_d = p.dir;
            __dmb();
            tail = tail + 1;
        }
        due += interval;
        interval += add;
    }
    due_d = due;
    interval_d = interval;
    left_d = left;
    add_d = add;
}

// ---- producer: the same planner and buffer target for all three ----

bool produce_one() {  // false if the queue is full or the moves have all been planned
    const uint32_t used = head - tail;
    if (linear()) {
        if (used + 2 > ring_words) return false;
        LinearPacket p;
        if (!(mode == 'A' ? live.next_linear(p) : live.next_merged(p))) {
            producer_done = true;
            return false;
        }
        ring[head & (ring_words - 1)] = (p.dir > 0 ? 1u : 0u) | (p.count - 1) << 1;
        ring[(head + 1) & (ring_words - 1)] = p.period - fixed_cycles;
        __dmb();
        head = head + 2;
        scheduled_end = live.last_time();
    } else if (mode == 'B') {
        if (used >= kRingRuns) return false;
        QuadPacket p;
        if (!live.next_quad(p)) {
            producer_done = true;
            return false;
        }
        runs[head % kRingRuns] = to_run(p);
        __dmb();
        head = head + 1;
        scheduled_end = live.last_time();
    } else if (mode == 'D') {
        if (used >= kRingInts) return false;
        IntPacket p;
        if (!live.next_int(p)) {
            producer_done = true;
            return false;
        }
        ints[head % kRingInts] = p;
        __dmb();
        head = head + 1;
        scheduled_end = live.last_time();
    } else {
        if (used >= ring_words) return false;
        if (!left_c) {
            QuadPacket p;
            if (!live.next_quad(p)) {
                producer_done = true;
                return false;
            }
            run_c = to_run(p);
            left_c = p.count;
        }
        uint32_t space = ring_words - used, n = left_c < space ? left_c : space;
        uint32_t h = head;
        left_c -= n;
        while (n--) {
            const uint32_t at = uint32_t(run_c.time >> 32);
            ring[h++ & (ring_words - 1)] = (at - previous_c - fixed_cycles) << 1 | run_c.dir;
            previous_c = at;
            run_c.time += run_c.gap;
            run_c.gap += run_c.add;
        }
        __dmb();
        head = h;
        // If the queue filled up partway, count only the steps that went in.
        scheduled_end = live.last_time();
        if (left_c) scheduled_end -= uint32_t(uint32_t(int64_t(scheduled_end)) - previous_c);
    }
    const uint32_t now_used = head - tail;
    if (now_used > ring_high_water) ring_high_water = now_used;
    return true;
}

void fill() {
    while (ended == End::None && !producer_done) {
        const double now = running ? double(int64_t(timer_now() - start_time)) : 0;
        if (scheduled_end - now >= buffer_cycles) break;
        if (!live.ready()) {
            ++starved;
            break;
        }
        if (!produce_one()) break;
        if (!by_irq() && !dma_words) {
            const uint32_t save = save_and_disable_interrupts();
            start_dma();
            restore_interrupts(save);
        }
    }
}

bool refill_tick(repeating_timer_t*) {
    if (!running || ended != End::None) return true;
    const uint32_t start = cycles();
    const uint32_t isr_before = uint32_t(isr_stat.total);
    if (!producer_done) {
        const double buffered = scheduled_end - double(int64_t(timer_now() - start_time));
        if (buffered < min_buffer) min_buffer = buffered;
        fill();
    }
    if (!by_irq() && producer_done && head == tail && !dma_words &&
        pio_sm_is_tx_fifo_empty(out_pio, sm)) {
        if (!drain_check) {
            clear_stall();
            drain_check = true;
        } else if (tx_stalled()) {
            set_ended(End::Complete);
        }
    }
    // Leave out the step and DMA interrupts that ran during this refill.
    // Read the interrupt total first. An interrupt between the two reads then makes
    // the result slightly high, rather than wrapping below zero.
    const uint32_t in_isr = uint32_t(isr_stat.total) - isr_before;
    add_stat(refill_stat, cycles() - start - in_isr);
    return true;
}

// Two cores: keeps the span queue full. Runs on core 0.
bool feed_tick(repeating_timer_t*) {
    const uint32_t start = cycles();
    span_queue.feed(look_ahead);
    add_stat(feed_stat, cycles() - start);
    return true;
}

// ---- setup ----

void setup_output() {
    const uint offset = linear() ? offset_a : mode == 'C' ? offset_c
                      : fast_pulse ? offset_b_fast : offset_b;
    pio_sm_set_enabled(out_pio, sm, false);
    pio_sm_config c = linear() ? abc_batch_program_get_default_config(offset)
                    : mode == 'C' ? abc_delay_program_get_default_config(offset)
                    : fast_pulse ? abc_pulse_fast_program_get_default_config(offset)
                                 : abc_pulse_program_get_default_config(offset);
    sm_config_set_sideset_pins(&c, config::kStepPin);
    sm_config_set_out_pins(&c, config::kDirPin, 1);
    sm_config_set_out_shift(&c, true, false, 32);
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
    const uint32_t pins = 1u << config::kStepPin | 1u << config::kDirPin;
    pio_sm_set_pins_with_mask(out_pio, sm, 0, pins);
    pio_sm_set_pindirs_with_mask(out_pio, sm, pins, pins);
    pio_sm_init(out_pio, sm, offset, &c);
    pio_sm_put(out_pio, sm, high_delay);
    pio_sm_exec(out_pio, sm, pio_encode_pull(false, true));
    pio_sm_exec(out_pio, sm, pio_encode_mov(pio_isr, pio_osr));
    if (mode == 'C') {
        // Empty the OSR so the first OUT loads a new word, then turn on autopull.
        pio_sm_exec(out_pio, sm, pio_encode_out(pio_null, 32));
        hw_set_bits(&out_pio->sm[sm].shiftctrl, PIO_SM0_SHIFTCTRL_AUTOPULL_BITS);
    }
}

void setup_capture() {
    pio_sm_set_enabled(in_pio, capture_sm, false);
    pio_sm_set_enabled(in_pio, counter_sm, false);
    dma_channel_abort(capture_dma);

    pio_sm_config c = abc_capture_program_get_default_config(capture_offset);
    sm_config_set_jmp_pin(&c, config::kStepPin);
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_RX);
    pio_sm_init(in_pio, capture_sm, capture_offset + abc_capture_offset_lo, &c);
    pio_sm_exec(in_pio, capture_sm, pio_encode_mov_not(pio_x, pio_null));
    dma_channel_config d = dma_channel_get_default_config(capture_dma);
    channel_config_set_read_increment(&d, false);
    channel_config_set_write_increment(&d, true);
    channel_config_set_dreq(&d, pio_get_dreq(in_pio, capture_sm, false));
    dma_channel_configure(capture_dma, &d, capture, &in_pio->rxf[capture_sm], kCapture, true);

    pio_sm_config n = abc_counter_program_get_default_config(counter_offset);
    sm_config_set_in_pins(&n, config::kStepPin);
    pio_sm_init(in_pio, counter_sm, counter_offset, &n);
    pio_sm_exec(in_pio, counter_sm, pio_encode_mov_not(pio_x, pio_null));
    pio_sm_set_enabled(in_pio, counter_sm, true);
    pio_sm_set_enabled(in_pio, capture_sm, true);
}

uint32_t read_edges() {
    pio_sm_exec(in_pio, counter_sm, pio_encode_mov(pio_isr, pio_x));
    pio_sm_exec(in_pio, counter_sm, pio_encode_push(false, false));
    return ~pio_sm_get_blocking(in_pio, counter_sm);
}

// ---- checking the captured edges, after the run ----

// Planned step times, one at a time: either ideal or as packed for A, B or C.
class IdealTimes {
public:
    void begin(uint32_t total) {
        ideal.begin(moves, move_count, total, config_);
        span_ = {};
        i_ = 0;
    }
    bool next(double& t) {
        while (i_ >= span_.count) {
            i_ = 0;
            if (!ideal.next(span_)) {
                span_.count = 0;
                return false;
            }
        }
        t = span_.time(i_++);
        return true;
    }
private:
    Span span_{};
    uint32_t i_ = 0;
};

class PackedTimes {
public:
    void begin(uint32_t total) {
        check.begin(moves, move_count, total, config_, linear() ? kOverheadA : 0);
        left_ = 0;
        at_ = 0;
    }
    bool next(double& t) {
        if (mode == 'D') {
            if (!left_) {
                if (!check.next_int(int_)) return false;
                left_ = int_.count;
                gap_ = int_.interval;
            }
            at_ += gap_;
            gap_ += int_.add;
            t = at_;
        } else if (linear()) {
            if (!left_) {
                if (!(mode == 'A' ? check.next_linear(linear_) : check.next_merged(linear_))) {
                    return false;
                }
                left_ = linear_.count;
                at_ += kOverheadA;
            }
            at_ += linear_.period;
            t = at_;
        } else {
            if (!left_) {
                QuadPacket q;
                if (!check.next_quad(q)) return false;
                run_ = to_run(q);
                left_ = q.count;
                high_ = std::floor(q.t0) - double(uint32_t(run_.time >> 32));
            }
            const uint32_t before = uint32_t(run_.time >> 32);
            t = high_ + before;
            run_.time += run_.gap;
            run_.gap += run_.add;
            if (uint32_t(run_.time >> 32) < before) high_ += 4294967296.0;
        }
        --left_;
        return true;
    }
private:
    LinearPacket linear_{};
    IntPacket int_{};
    double gap_ = 0;
    StepRun run_{};
    uint32_t left_ = 0;
    double at_ = 0, high_ = 0;
};

struct Errors {
    double sum = 0, squares = 0, worst = 0;
    uint32_t n = 0;
    uint32_t bins[4000]{};  // 2 cycles each, the rest go in the last bin
    void add(double e) {
        e = std::fabs(e);
        squares += e * e;
        if (e > worst) worst = e;
        ++n;
        const uint32_t b = uint32_t(e / 2);
        ++bins[b < 3999 ? b : 3999];
    }
    double rms() const { return n ? std::sqrt(squares / n) : 0; }
    double p999() const {  // the top of the bin
        uint32_t above = n / 1000, i = 3999;
        for (uint32_t seen = bins[i]; seen <= above && i > 0; seen += bins[i]) --i;
        const double top = 2.0 * (i + 1);
        return i == 3999 || top > worst ? worst : top;
    }
};
Errors jitter, packing, total_error;
IdealTimes ideal_times;
PackedTimes packed_times;

void analyze(uint32_t total, uint32_t captured) {
    jitter = {};
    packing = {};
    total_error = {};
    // Remove the fixed delay between the schedule and the capture: subtract the mean.
    double mean = 0, t, want;
    packed_times.begin(total);
    uint32_t n = 0;
    for (; n < captured && packed_times.next(t); ++n) {
        mean += (2.0 * (0xffffffffu - capture[n]) + 3.0 * n - t - mean) / (n + 1);
    }
    packed_times.begin(total);
    ideal_times.begin(total);
    for (uint32_t k = 0; k < n && packed_times.next(t) && ideal_times.next(want); ++k) {
        const double seen = 2.0 * (0xffffffffu - capture[k]) + 3.0 * k - mean;
        jitter.add(seen - t);
        packing.add(t - want);
        total_error.add(seen - want);
    }
}

// Steps in the next packet from `check`, or 0 at the end.
uint32_t next_check_packet() {
    LinearPacket l;
    QuadPacket q;
    IntPacket d;
    switch (mode) {
        case 'A': return check.next_linear(l) ? l.count : 0;
        case '2': return check.next_merged(l) ? l.count : 0;
        case 'D': return check.next_int(d) ? d.count : 0;
        default: return check.next_quad(q) ? to_run(q).count : 0;
    }
}

// Measures CPU load: it takes longer when interrupts use the core. Each core has its
// own copy in its own RAM bank, so the copies don't slow each other down.
#define SPIN_LOOP asm volatile(".p2align 2\n1: subs %0, %0, #1\nbne 1b\n" : "+l"(iterations) : : "cc")
void __noinline __scratch_y("spin0") spin_loop(uint32_t iterations) { SPIN_LOOP; }
void __noinline __scratch_x("spin1") spin_loop_core1(uint32_t iterations) { SPIN_LOOP; }

void start_refills(alarm_pool_t* pool) {
    hard_assert(alarm_pool_add_repeating_timer_us(pool, -config::kRefillPeriodUs, refill_tick,
                                                  nullptr, &refill_timer));
}

// Starts a queue of A, A2 or C packets.
void start_pio() {
    const uint32_t save = save_and_disable_interrupts();
    clear_stall();
    start_time = timer_now();
    pio_sm_set_enabled(out_pio, sm, true);
    running = true;
    restore_interrupts(save);
}

void core1_main() {
    m33_hw->demcr |= M33_DEMCR_TRCENA_BITS;
    m33_hw->dwt_ctrl |= M33_DWT_CTRL_CYCCNTENA_BITS;
    // These interrupts run on the core that sets them up.
    core1_alarms = alarm_pool_create_with_unused_hardware_alarm(4);
    irq_set_exclusive_handler(DMA_IRQ_1, dma_isr);
    irq_set_priority(DMA_IRQ_1, PICO_HIGHEST_IRQ_PRIORITY);
    irq_set_enabled(DMA_IRQ_1, true);

    for (;;) {
        const Core1 job = core1.load(std::memory_order_acquire);
        if (job == Core1::Spin) {
            const uint64_t start = time_us_64();
            spin_loop_core1(core1_iterations);
            core1_spin_us = time_us_64() - start;
            core1.store(Core1::Done, std::memory_order_release);
        } else if (job == Core1::Start) {
            live.begin(span_queue, config_, kOverheadA);
            // Fill the first queue. Core 0 is adding spans meanwhile.
            uint32_t before;
            do {
                while (!live.ready()) tight_loop_contents();
                before = head;
                fill();
            } while (!producer_done && head != before && scheduled_end < buffer_cycles);
            starved = 0;  // waiting is expected before the start
            const bool ok = scheduled_end > 0;
            if (ok) {
                start_pio();
                start_refills(core1_alarms);
            } else {
                start_time = timer_now();
                set_ended(End::Complete);
            }
            core1.store(Core1::Running, std::memory_order_release);

            busy_wait_us(50000);
            const bool moving_start = ended == End::None;
            const uint64_t start = time_us_64();
            spin_loop_core1(core1_iterations);
            core1_spin_us = time_us_64() - start;
            core1_spin_valid = moving_start && ended == End::None;
            while (ended == End::None) tight_loop_contents();
            if (ok) cancel_repeating_timer(&refill_timer);
            running = false;
            core1.store(Core1::Done, std::memory_order_release);
        } else {
            __wfe();  // asleep, so it can't slow core 0 down
        }
    }
}

void start_core1(Core1 job, uint32_t iterations) {
    core1_iterations = iterations;
    core1.store(job, std::memory_order_release);
    __sev();
}

void wait_for_core1() {
    while (core1.load(std::memory_order_acquire) != Core1::Done) tight_loop_contents();
    core1.store(Core1::Idle, std::memory_order_release);
}

// Interrupts must be off. The queue must hold at least one packet.
void start_d() {
    const IntPacket& p = ints[0];
    start_time = timer_now() + 150000;  // start in 1 ms
    due_d = cycles() + 150000 + p.interval;
    interval_d = p.interval + p.add;
    add_d = p.add;
    left_d = p.count;
    dir_d = p.dir;
    tail = 1;
    arm_systick(due_d - cycles());
    systick_hw->csr = 7;  // CPU clock, interrupt on, counter on
}

void run(char which, uint32_t total, uint32_t iterations, bool both_cores) {
    mode = which;
    two_cores = both_cores;
    running = false;
    ended = End::None;
    head = tail = dma_words = 0;
    producer_done = drain_check = false;
    ring_high_water = 0;
    scheduled_end = 0;
    min_buffer = 1e18;
    left_c = previous_c = 0;
    max_late = steps_b = 0;
    isr_stat.count = isr_stat.max = refill_stat.count = refill_stat.max = 0;
    isr_stat.total = refill_stat.total = 0;
    feed_stat.count = feed_stat.max = 0;
    feed_stat.total = 0;
    starved = 0;
    core1_spin_us = 0;
    core1_spin_valid = false;
    dma_channel_set_irq0_enabled(dma, !two_cores);
    dma_channel_set_irq1_enabled(dma, two_cores);
    setup_output();
    setup_capture();
    if (!two_cores) {
        live.begin(moves, move_count, total, config_, linear() ? kOverheadA : 0);
        fill();
    }

    // Not head != tail: DMA may already have moved a short first queue into the FIFO.
    const bool ok = !two_cores && scheduled_end > 0;
    if (two_cores) {
        look_ahead.begin(moves, move_count, total, config_);
        span_queue.begin(spans);
        start_core1(Core1::Start, iterations);
        while (core1.load(std::memory_order_acquire) == Core1::Start) span_queue.feed(look_ahead);
        hard_assert(add_repeating_timer_us(-config::kRefillPeriodUs, feed_tick, nullptr, &feed_timer));
    } else if (ok) {
        const uint32_t save = save_and_disable_interrupts();
        if (by_irq()) clear_stall();
        if (mode == 'B') {
            pio_sm_set_enabled(out_pio, sm, true);
            run_b = runs[0];
            tail = 1;
            left_b = run_b.count;
            start_time = timer_now() + 150000;  // start in 1 ms
            base_b = uint32_t(start_time);
            due_b = base_b + uint32_t(run_b.time >> 32);
            running = true;
            timer1_hw->intr = 1;
            timer1_hw->alarm[0] = due_b;
        } else if (mode == 'D') {
            pio_sm_set_enabled(out_pio, sm, true);
            start_d();
            running = true;
        } else {
            start_pio();
        }
        restore_interrupts(save);
        start_refills(alarm_pool_get_default());
    } else {
        start_time = timer_now();
        set_ended(End::Complete);
    }

    sleep_ms(50);
    const bool moving_start = ended == End::None;
    const uint64_t spin_start = time_us_64();
    spin_loop(iterations);
    const uint64_t spin_us = time_us_64() - spin_start;
    const bool moving_end = ended == End::None;
    while (ended == End::None) {
        if (getchar_timeout_us(0) >= 0) stop_output(End::Aborted);
    }
    if (two_cores) {
        wait_for_core1();
        cancel_repeating_timer(&feed_timer);
    }
    if (ok) cancel_repeating_timer(&refill_timer);
    running = false;
    sleep_ms(1);  // let B's last pulse finish

    pio_sm_set_enabled(out_pio, sm, false);
    systick_hw->csr = 0;
    timer1_hw->armed = 1;
    timer1_hw->intr = 1;
    dma_channel_set_irq0_enabled(dma, false);
    dma_channel_set_irq1_enabled(dma, false);
    dma_channel_abort(dma);
    dma_channel_acknowledge_irq0(dma);
    dma_channel_acknowledge_irq1(dma);
    const uint32_t edges = read_edges();
    pio_sm_set_enabled(in_pio, capture_sm, false);
    const uint32_t captured = kCapture - (dma_hw->ch[capture_dma].transfer_count & 0x0fffffffu);
    dma_channel_abort(capture_dma);

    // Plan again to get the expected number of steps and packets.
    uint32_t steps = 0, packets = 0;
    check.begin(moves, move_count, total, config_, linear() ? kOverheadA : 0);
    while (const uint32_t n = next_check_packet()) {
        steps += n;
        ++packets;
    }
    const double planned = check.source().end_time(), clamped = check.clamped();
    analyze(total, captured);

    const uint32_t unit = mode == 'B' ? sizeof(StepRun) : mode == 'D' ? sizeof(IntPacket) : 4;
    printf("{\"type\":\"result\",\"cores\":%d,\"spin1_us\":%llu,\"spin1_valid\":%s,"
           "\"starved\":%lu,\"feed_cycles\":%llu,\"feed_max\":%lu,",
           two_cores ? 2 : 1, core1_spin_us, core1_spin_valid ? "true" : "false",
           (unsigned long)starved, (unsigned long long)feed_stat.total,
           (unsigned long)feed_stat.max);
    printf("\"mode\":\"%s\",\"result\":\"%s\",\"moves\":%lu,\"steps\":%lu,"
           "\"edges\":%lu,\"packets\":%lu,\"delayed_steps\":%.0f,\"planned_s\":%.6f,"
           "\"elapsed_s\":%.6f,",
           mode_name(), end_name(ended), (unsigned long)total, (unsigned long)steps,
           (unsigned long)edges, (unsigned long)packets, clamped, planned / 150e6,
           double(int64_t(uint64_t(end_time) - start_time)) / 150e6);
    printf("\"spin_us\":%llu,\"spin_valid\":%s,\"isr_count\":%lu,\"isr_cycles\":%llu,"
           "\"isr_max\":%lu,\"refill_count\":%lu,\"refill_cycles\":%llu,\"refill_max\":%lu,",
           spin_us, moving_start && moving_end ? "true" : "false",
           (unsigned long)isr_stat.count, (unsigned long long)isr_stat.total,
           (unsigned long)isr_stat.max, (unsigned long)refill_stat.count,
           (unsigned long long)refill_stat.total, (unsigned long)refill_stat.max);
    printf("\"queue_bytes\":%lu,\"min_buffer_us\":%.1f,\"max_late_us\":%.3f,\"captured\":%lu,"
           "\"jitter_rms_us\":%.4f,\"jitter_p999_us\":%.4f,\"jitter_max_us\":%.4f,"
           "\"packing_rms_us\":%.4f,\"packing_max_us\":%.4f,"
           "\"total_rms_us\":%.4f,\"total_p999_us\":%.4f,\"total_max_us\":%.4f}\n",
           (unsigned long)(ring_high_water * unit), min_buffer > 1e17 ? -1.0 : min_buffer / 150,
           max_late / 150.0, (unsigned long)jitter.n, jitter.rms() / 150, jitter.p999() / 150,
           jitter.worst / 150, packing.rms() / 150, packing.worst / 150,
           total_error.rms() / 150, total_error.p999() / 150, total_error.worst / 150);
}

const char* mode_name() {
    static const char names[][3] = {"A", "A2", "B", "C", "D"};
    return names[mode == '2' ? 1 : mode == 'A' ? 0 : mode - 'B' + 2];
}

// Time just the planning, with nothing else running. "with_packing" includes
// look-ahead, and "with_delays" adds C's delays. "with_step_times" is look-ahead
// plus every ideal step time. D needs all of those. The others need only some.
void plan_cost(char which, uint32_t total) {
    mode = which;
    uint64_t t = timer_now();
    ideal.begin(moves, move_count, total, config_);
    Span span;
    while (ideal.next(span)) {}
    const uint64_t look_ahead = timer_now() - t;

    double when = 0, sum = 0;
    t = timer_now();
    ideal_times.begin(total);
    while (ideal_times.next(when)) sum += when;
    const uint64_t step_times = timer_now() - t;

    uint32_t sink = 0;
    t = timer_now();
    check.begin(moves, move_count, total, config_, linear() ? kOverheadA : 0);
    while (const uint32_t n = next_check_packet()) sink += n;
    const uint64_t pack = timer_now() - t;

    uint64_t full = pack;
    if (mode == 'C') {
        QuadPacket q;
        t = timer_now();
        check.begin(moves, move_count, total, config_, 0);
        uint32_t h = 0, previous = 0;
        while (check.next_quad(q)) {
            StepRun r = to_run(q);
            for (uint32_t i = 0; i < r.count; ++i) {
                const uint32_t at = uint32_t(r.time >> 32);
                ring[h++ & (ring_words - 1)] = (at - previous - fixed_cycles) << 1 | r.dir;
                previous = at;
                r.time += r.gap;
                r.gap += r.add;
            }
        }
        full = timer_now() - t;
    }
    asm volatile("" : : "r"(sink), "r"(uint32_t(int64_t(sum))));
    printf("{\"type\":\"plan\",\"mode\":\"%s\",\"look_ahead\":%llu,\"with_step_times\":%llu,"
           "\"with_packing\":%llu,\"with_delays\":%llu}\n",
           mode_name(), look_ahead, step_times, pack, full);
}

// B or D alone, like Klipper's benchmark: constant speed, add = 0, and every packet
// queued before it starts. Nothing is planned or refilled while it runs.
void step_only(char which, uint32_t period, uint32_t packets) {
    constexpr uint32_t kCount = 60000;
    mode = which;
    running = false;
    ended = End::None;
    head = tail = dma_words = 0;
    max_late = steps_b = 0;
    isr_stat.count = isr_stat.max = 0;
    isr_stat.total = 0;
    setup_output();
    setup_capture();
    for (uint32_t i = 0; i < packets; ++i) {
        if (mode == 'B') {
            const uint32_t first = uint32_t(uint64_t(period) * (uint64_t(kCount) * i + 1));
            runs[i] = {uint64_t(first) << 32, uint64_t(period) << 32, 0, kCount, 1};
        } else {
            ints[i] = {period, 0, uint16_t(kCount), 1};
        }
    }
    head = packets;
    producer_done = true;
    const uint32_t save = save_and_disable_interrupts();
    pio_sm_set_enabled(out_pio, sm, true);
    running = true;
    if (mode == 'B') {
        run_b = runs[0];
        tail = 1;
        left_b = run_b.count;
        start_time = timer_now() + 150000;
        base_b = uint32_t(start_time);
        due_b = base_b + uint32_t(run_b.time >> 32);
        timer1_hw->intr = 1;
        timer1_hw->alarm[0] = due_b;
    } else {
        start_d();
    }
    restore_interrupts(save);
    while (ended == End::None) tight_loop_contents();
    running = false;
    sleep_ms(1);
    pio_sm_set_enabled(out_pio, sm, false);
    systick_hw->csr = 0;
    timer1_hw->armed = 1;
    timer1_hw->intr = 1;
    const uint32_t edges = read_edges();
    pio_sm_set_enabled(in_pio, capture_sm, false);
    dma_channel_abort(capture_dma);
    const uint64_t steps = uint64_t(kCount) * packets;
    printf("{\"type\":\"step_only\",\"mode\":\"%s\",\"result\":\"%s\",\"period\":%lu,"
           "\"steps\":%llu,\"edges\":%lu,\"planned_s\":%.6f,\"elapsed_s\":%.6f,"
           "\"max_late_us\":%.3f}\n",
           mode_name(), end_name(ended), (unsigned long)period, steps, (unsigned long)edges,
           double(steps) * period / 150e6,
           double(int64_t(uint64_t(end_time) - start_time)) / 150e6,
           mode == 'B' ? max_late / 150.0 : -1.0);
}

bool by_irq_mode(char m) { return m == 'B' || m == 'D'; }

void handle(char* line) {
    const char* cmd = strtok(line, " ");
    if (!cmd) return;
    const char* args[40];
    int n = 0;
    while (n < 40 && (args[n] = strtok(nullptr, " "))) ++n;
    const auto number = [&](int i) { return strtod(args[i], nullptr); };
    const auto error = [](const char* text) { printf("{\"type\":\"error\",\"message\":\"%s\"}\n", text); };
    // "A2" is mode '2'
    const char which = n < 1 ? 0 : !strcmp(args[0], "A2") ? '2'
                     : strlen(args[0]) == 1 && strchr("ABCD", args[0][0]) ? args[0][0] : 0;
    const bool valid_mode = which != 0;

    if (!strcmp(cmd, "status")) {
        printf("{\"type\":\"status\",\"firmware\":\"abc_bench\",\"driver_off\":%s,\"moves\":%lu}\n",
               gpio_get(config::kEnablePin) ? "true" : "false", (unsigned long)move_count);
    } else if (!strcmp(cmd, "clear")) {
        move_count = 0;
        printf("{\"type\":\"ok\"}\n");
    } else if (!strcmp(cmd, "m") && n > 0 && n % 3 == 0) {
        if (move_count + n / 3 > kMaxMoves) return error("too many moves");
        for (int i = 0; i < n; i += 3) {
            moves[move_count++] = {float(number(i)), float(number(i + 1)), float(number(i + 2))};
        }
        printf("{\"type\":\"ok\"}\n");
    } else if (!strcmp(cmd, "cfg") && n == 4) {  // accel, corner speed, tolerance us, buffer us
        const double accel = number(0), corner = number(1), tol = number(2), buffer = number(3);
        if (!(accel > 0 && corner >= 0 && tol >= 0 && buffer >= 1000 && buffer <= 1e6)) {
            return error("bad config");
        }
        config_.accel = accel;
        config_.corner_speed = corner;
        config_.tolerance = tol * 150;
        buffer_cycles = buffer * 150;
        printf("{\"type\":\"ok\"}\n");
    } else if (!strcmp(cmd, "setup") && n == 5) {
        // HIGH MIN_GAP MAX_COUNT HALF_GAP_LIMIT RING_WORDS. Normal: 450 900 512 1 4096
        const double high = number(0), gap = number(1), most = number(2), words = number(4);
        const uint32_t w = words >= 256 && words <= kMaxRingWords ? uint32_t(words) : 0;
        if (!(high >= 2 && high <= kNormalHigh && gap >= high + 3 && gap <= 100000 &&
              most >= 1 && most <= 65535 && w && !(w & (w - 1)))) {
            return error("bad setup");
        }
        high_delay = uint32_t(high) - 2;
        fixed_cycles = uint32_t(high) + 3;
        fast_pulse = gap < kNormalGap;
        config_.min_gap = std::floor(gap);
        config_.max_count = uint32_t(most);
        config_.half_gap_limit = number(3) != 0;
        ring_words = w;
        printf("{\"type\":\"ok\"}\n");
    } else if (!strcmp(cmd, "idle") && n == 1) {  // both cores at once
        start_core1(Core1::Spin, uint32_t(number(0)));
        const uint64_t start = time_us_64();
        spin_loop(uint32_t(number(0)));
        const uint64_t took = time_us_64() - start;
        wait_for_core1();
        printf("{\"type\":\"idle\",\"spin_us\":%llu,\"spin1_us\":%llu}\n", took, core1_spin_us);
    } else if (!strcmp(cmd, "run") && (n == 3 || (n == 4 && !strcmp(args[3], "2") &&
               (which == 'A' || which == '2'))) && valid_mode && move_count && number(1) >= 1 &&
               number(2) >= 1) {
        run(which, uint32_t(number(1)), uint32_t(number(2)), n == 4);
    } else if (!strcmp(cmd, "plan") && n == 2 && valid_mode && move_count && number(1) >= 1) {
        plan_cost(which, uint32_t(number(1)));
    } else if (!strcmp(cmd, "steponly") && n == 3 && by_irq_mode(which) && number(1) >= 20 &&
               number(1) <= 100000 && number(2) >= 1 && number(2) <= 256) {
        step_only(which, uint32_t(number(1)), uint32_t(number(2)));
    } else {
        error("status | clear | m DX DY SPEED ... | cfg ACCEL CORNER TOL_US BUFFER_US | "
              "setup HIGH MIN_GAP MAX_COUNT HALF_GAP_LIMIT RING_WORDS | "
              "idle N | run A/A2/B/C/D MOVES N | run A/A2 MOVES N 2 (both cores) | plan A/A2/B/C/D MOVES | "
              "steponly B/D PERIOD PACKETS");
    }
}
}  // namespace

int main() {
    // Driver off first, and it stays off.
    gpio_init(config::kEnablePin);
    gpio_put(config::kEnablePin, true);
    gpio_set_dir(config::kEnablePin, GPIO_OUT);
    stdio_init_all();
    hard_assert(clock_get_hz(clk_sys) == 150000000);
    m33_hw->demcr |= M33_DEMCR_TRCENA_BITS;
    m33_hw->dwt_ctrl |= M33_DWT_CTRL_CYCCNTENA_BITS;

    sm = pio_claim_unused_sm(out_pio, true);
    capture_sm = pio_claim_unused_sm(in_pio, true);
    counter_sm = pio_claim_unused_sm(in_pio, true);
    offset_a = pio_add_program(out_pio, &abc_batch_program);
    offset_b = pio_add_program(out_pio, &abc_pulse_program);
    offset_b_fast = pio_add_program(out_pio, &abc_pulse_fast_program);
    offset_c = pio_add_program(out_pio, &abc_delay_program);
    capture_offset = pio_add_program(in_pio, &abc_capture_program);
    counter_offset = pio_add_program(in_pio, &abc_counter_program);
    mode = 'A';
    setup_output();
    pio_gpio_init(out_pio, config::kStepPin);
    pio_gpio_init(out_pio, config::kDirPin);

    dma = dma_claim_unused_channel(true);
    capture_dma = dma_claim_unused_channel(true);
    dma_channel_config d = dma_channel_get_default_config(dma);
    channel_config_set_dreq(&d, pio_get_dreq(out_pio, sm, true));
    dma_channel_configure(dma, &d, &out_pio->txf[sm], nullptr, 0, false);
    dma_channel_set_irq0_enabled(dma, true);
    irq_set_exclusive_handler(DMA_IRQ_0, dma_isr);
    irq_set_priority(DMA_IRQ_0, PICO_HIGHEST_IRQ_PRIORITY);
    irq_set_enabled(DMA_IRQ_0, true);

    timer1_hw->source = TIMER_SOURCE_CLK_SYS_VALUE_CLK_SYS;  // count at 150 MHz
    timer1_hw->inte = 1;
    irq_set_exclusive_handler(TIMER1_IRQ_0, step_isr);
    irq_set_priority(TIMER1_IRQ_0, PICO_HIGHEST_IRQ_PRIORITY);
    irq_set_enabled(TIMER1_IRQ_0, true);

    static uint32_t core1_stack[1024];
    multicore_launch_core1_with_stack(core1_main, core1_stack, sizeof core1_stack);

    systick_hw->csr = 0;
    exception_set_exclusive_handler(SYSTICK_EXCEPTION, step_isr_d);
    exception_set_priority(SYSTICK_EXCEPTION, PICO_HIGHEST_IRQ_PRIORITY);

    static char line[512];
    size_t length = 0;
    bool overflow = false;
    while (true) {
        const int c = getchar_timeout_us(1000);
        if (c == '\n' || c == '\r') {
            line[length] = 0;
            if (overflow) printf("{\"type\":\"error\",\"message\":\"line too long\"}\n");
            else handle(line);
            length = 0;
            overflow = false;
        } else if (c >= 0) {
            if (length < sizeof(line) - 1) line[length++] = char(c);
            else overflow = true;
        }
    }
}
