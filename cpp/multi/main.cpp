// Four-axis benchmark: one core, fixed cores, or sharing packing jobs between cores.
// SEPARATE from the motor firmware. EN is held high (driver off), no command can change
// it, and this never uses the driver's STEP and DIR pins (GP3 and GP4).
//
// Axis i steps on GP(6 + 2i), with DIR on GP(7 + 2i): GP6 to GP13.
//   One core: core 0 does everything.
//   Fixed:    core 0 does look-ahead and axes 0 and 2. Core 1 does axes 1 and 3.
//   Dynamic:  either core takes any job. Each axis still has one core for its output
//             (DMA and its interrupt), the same one as in Fixed.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <initializer_list>

#include "config.hpp"
#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/pio.h"
#include "hardware/structs/m33.h"
#include "hardware/structs/timer.h"
#include "hardware/sync.h"
#include "multi.pio.h"
#include "multi_axis.hpp"
#include "pico/multicore.h"
#include "pico/stdlib.h"

namespace {
constexpr uint kFirstPin = 6;
constexpr uint32_t kNormalHigh = 450;        // 3 us pulse at 150 MHz
constexpr uint32_t kOverhead = 8;            // see multi.pio
constexpr uint32_t kMaxMoves = 2048;
constexpr uint32_t kWords = 2048;            // per axis: 1,024 packets. Power of two
constexpr uint32_t kMaxDmaWords = 64;
constexpr uint32_t kCaptureBits = 12;
constexpr uint32_t kCapture = 1u << kCaptureBits;  // the last edges whose times are kept
constexpr int64_t kCommit = int64_t(config::kCommitUs) * 150;
constexpr uint32_t kAllSms = (1u << kAxes) - 1;
constexpr int64_t kLongestRun = 60ll * 150000000;

enum class Mode { One, Fixed, Dynamic };
enum class End : uint32_t { None, Complete, Underrun, Timeout };
const char* mode_name(Mode m) { return m == Mode::One ? "one" : m == Mode::Fixed ? "fixed" : "dynamic"; }
const char* end_name(End e) {
    switch (e) {
        case End::None: return "none";
        case End::Complete: return "complete";
        case End::Underrun: return "underrun";
        case End::Timeout: return "timeout";
    }
    return "?";
}

AxisMove moves[kMaxMoves];
uint32_t move_count = 0;
MotionConfig config_;
uint32_t pulse_high = kNormalHigh;
int64_t queue_cycles = 20 * 150000;
MultiAxis planner(kAxes, kOverhead);

// Everything here belongs to the axis's output core, except that core 0's empty_isr()
// reads it, and core 0 sets it up.
struct Output {
    uint32_t words[kWords];
    volatile uint32_t head, tail, dma_words;
    int64_t committed;        // schedule time at the end of the newest packet sent
    uint32_t hash, steps, packets, waits;
    int64_t position;
    uint32_t dir;             // a wait keeps the last direction
    volatile bool finished;
    int dma, capture_dma;
};
Output outputs[kAxes];
alignas(kCapture * 4) uint32_t capture[kAxes][kCapture];

const PIO out_pio = pio0, count_pio = pio1, time_pio = pio2;
uint offset_out, offset_count, offset_time;

Mode mode;
volatile bool running, hold_output;
volatile bool sending[2];
volatile End ended;
volatile int ended_axis;
uint64_t start_time;
volatile uint64_t end_time;
int starve_axis = -1;         // stop packing this axis
int64_t starve_at = 0;        // after this time, in cycles

// Each is only changed by its own core.
struct CoreStats {
    volatile uint32_t isr_total;  // wraps. Only differences are used
    uint32_t jobs, longest_job, idle_chunks, isrs, longest_isr, ticks, longest_tick;
    uint64_t job_cycles, isr_cycles, tick_cycles, span_cycles;
    uint64_t chunk_cycles_x1000;
};
CoreStats stats[2];
repeating_timer_t timers[2];
alarm_pool_t* pools[2];

inline uint32_t cycles() { return m33_hw->dwt_cyccnt; }

uint64_t timer_now() {
    for (;;) {
        const uint32_t high = timer1_hw->timerawh;
        const uint32_t low = timer1_hw->timerawl;
        if (timer1_hw->timerawh == high) return uint64_t(high) << 32 | low;
    }
}

int owner(int axis) { return mode == Mode::One ? 0 : axis & 1; }

uint32_t jobs_for(int core) {
    if (mode != Mode::Fixed) return MultiAxis::kAnyJob;
    return core ? 0b1010u : 0b0101u | MultiAxis::kLookAheadJob;
}

// One write stops every axis at the same moment.
void __not_in_flash_func(stop_output)(End reason, int axis) {
    const uint32_t save = save_and_disable_interrupts();
    if (ended == End::None) {
        hw_clear_bits(&out_pio->ctrl, kAllSms);
        end_time = timer_now();
        ended_axis = axis;
        __dmb();
        ended = reason;
    }
    restore_interrupts(save);
}

// ---- Output ----

// On the axis's output core, in its DMA interrupt or with interrupts off.
void __not_in_flash_func(start_dma)(Output& o) {
    const uint32_t available = o.head - o.tail;
    if (o.dma_words || !available || ended != End::None) return;
    const uint32_t index = o.tail & (kWords - 1);
    uint32_t n = available;
    if (n > kMaxDmaWords) n = kMaxDmaWords;
    if (n > kWords - index) n = kWords - index;
    o.dma_words = n;
    __dmb();
    dma_hw->ch[o.dma].transfer_count = n;
    dma_hw->ch[o.dma].al3_read_addr_trig = reinterpret_cast<uintptr_t>(&o.words[index]);
}

template <int Core>
void __not_in_flash_func(dma_isr)() {
    const uint32_t start = cycles();
    io_rw_32* const ints = Core ? &dma_hw->ints1 : &dma_hw->ints0;
    const uint32_t pending = *ints;
    for (Output& o : outputs) {
        if (!(pending & (1u << o.dma))) continue;
        *ints = 1u << o.dma;
        const uint32_t n = o.dma_words;
        o.tail = o.tail + n;
        __dmb();
        o.dma_words = 0;
        start_dma(o);
    }
    const uint32_t took = cycles() - start;
    CoreStats& s = stats[Core];
    s.isr_total = s.isr_total + took;
    s.isr_cycles += took;
    ++s.isrs;
    if (took > s.longest_isr) s.longest_isr = took;
}

// An axis had no packet to start. Either it has finished, or it has run out, and then
// every axis must stop.
void __not_in_flash_func(empty_isr)() {
    const uint32_t flags = out_pio->irq & kAllSms;
    out_pio->irq = flags;
    bool all = true;
    for (int i = 0; i < kAxes; ++i) {
        Output& o = outputs[i];
        if (flags & (1u << i)) {
            // axis_done() first. Once it's true, head can't change.
            if (planner.axis_done(i) && (__dmb(), o.head == o.tail) && !o.dma_words) o.finished = true;
            else stop_output(End::Underrun, i);
        }
        all = all && o.finished;
    }
    if (all) stop_output(End::Complete, -1);
}

__force_inline void add_hash(uint32_t& hash, uint32_t a, uint32_t b) {
    hash = (((hash << 5 | hash >> 27) ^ a) * 0x9e3779b1u) ^ b;
}

__force_inline int64_t packet_end(const MultiAxis::Packet& p) {
    return p.when + kOverhead + int64_t(p.period) * (p.count ? p.count : 1);
}

// Moves packets to the DMA queue until this axis has kCommit of motion there. They
// can't be taken back after that.
void send(int axis, int64_t now) {
    Output& o = outputs[axis];
    while (o.committed < now + kCommit && kWords - (o.head - o.tail) >= 2) {
        const MultiAxis::Packet* p = planner.next_to_send(axis);
        if (!p) break;
        if (p->count) {
            o.dir = p->forward;
            o.position += p->forward ? int64_t(p->count) : -int64_t(p->count);
            o.steps += p->count;
        } else {
            ++o.waits;
        }
        ++o.packets;
        const uint32_t a = o.dir | (p->count ? 2u | (p->count - 1) << 2 : 0u);
        const uint32_t b = p->period - (p->count ? pulse_high + 3 : 3);
        add_hash(o.hash, a, b);
        o.words[o.head & (kWords - 1)] = a;
        o.words[(o.head + 1) & (kWords - 1)] = b;
        o.committed = packet_end(*p);
        __dmb();
        o.head = o.head + 2;
        planner.sent(axis);
    }
}

void kick_dma(int axis) {
    if (outputs[axis].dma_words) return;
    const uint32_t save = save_and_disable_interrupts();
    start_dma(outputs[axis]);
    restore_interrupts(save);
}

void send_all(int core) {
    sending[core] = true;
    __dmb();
    if (!hold_output) {
        const int64_t now = int64_t(timer_now() - start_time);
        for (int i = 0; i < kAxes; ++i) {
            if (owner(i) != core) continue;
            send(i, now);
            kick_dma(i);
        }
    }
    __dmb();
    sending[core] = false;
}

// One job, without the DMA interrupts that ran during it.
bool do_job(int core, uint32_t mask) {
    CoreStats& s = stats[core];
    const uint32_t isr = s.isr_total;
    const uint32_t start = cycles();
    const bool any = planner.work(mask);
    const uint32_t took = cycles() - start - (s.isr_total - isr);
    if (any) {
        ++s.jobs;
        s.job_cycles += took;
        if (took > s.longest_job) s.longest_job = took;
    }
    return any;
}

bool tick(repeating_timer_t* t) {
    const int core = int(reinterpret_cast<intptr_t>(t->user_data));
    if (!running || ended != End::None) return true;
    CoreStats& s = stats[core];
    const uint32_t start = cycles(), isr = s.isr_total;
    const int64_t now = int64_t(timer_now() - start_time);
    planner.set_played(now);
    send_all(core);
    uint32_t mask = jobs_for(core);
    if (starve_axis >= 0 && now >= starve_at) mask &= ~(1u << starve_axis);
    while (ended == End::None && do_job(core, mask)) send_all(core);
    const uint32_t took = cycles() - start - (s.isr_total - isr);
    ++s.ticks;
    s.tick_cycles += took;
    if (took > s.longest_tick) s.longest_tick = took;
    return true;
}

// ---- CPU load ----
// Counts short idle loops. Interrupts leave time for fewer of them. Each core has its
// own copy in its own RAM bank, so they don't slow each other down.

constexpr uint32_t kSpin = 2000;
#define SPIN_LOOP asm volatile(".p2align 2\n1: subs %0, %0, #1\nbne 1b\n" : "+l"(n) : : "cc")
void __noinline __scratch_y("spin0") spin0(uint32_t n) { SPIN_LOOP; }
void __noinline __scratch_x("spin1") spin1(uint32_t n) { SPIN_LOOP; }
__force_inline void spin(int core) { core ? spin1(kSpin) : spin0(kSpin); }

// The same loop as a run, with nothing else to do except USB on core 0.
void calibrate(int core) {
    uint32_t chunks = 0;
    const uint64_t start = timer_now(), stop = start + 15000000;
    uint64_t now;
    while ((now = timer_now()) < stop) {
        spin(core);
        ++chunks;
    }
    stats[core].chunk_cycles_x1000 = (now - start) * 1000 / chunks;
}

void spin_until_end(int core) {
    uint32_t chunks = 0;
    while (ended == End::None) {
        if (timer_now() - start_time > uint64_t(kLongestRun)) stop_output(End::Timeout, -1);
        spin(core);
        ++chunks;
    }
    stats[core].idle_chunks = chunks;
    stats[core].span_cycles = end_time - start_time;
}

void start_tick(int core) {
    hard_assert(alarm_pool_add_repeating_timer_us(pools[core], -config::kRefillPeriodUs, tick,
                                                  reinterpret_cast<void*>(intptr_t(core)), &timers[core]));
}

// ---- Planning only ----

// Sends this core's packets nowhere.
void drain(int core) {
    for (int i = 0; i < kAxes; ++i) {
        if (owner(i) != core) continue;
        while (const MultiAxis::Packet* p = planner.next_to_send(i)) {
            Output& o = outputs[i];
            if (p->count) o.dir = p->forward;
            add_hash(o.hash, o.dir | (p->count ? 2u | (p->count - 1) << 2 : 0u),
                     p->period - (p->count ? pulse_high + 3 : 3));
            ++o.packets;
            if (p->count) o.steps += p->count; else ++o.waits;
            planner.sent(i);
        }
    }
}

void plan_until_end(int core) {
    const uint32_t mask = jobs_for(core);
    while (!planner.segment_done()) {
        do_job(core, mask);
        drain(core);
    }
}

// ---- Core 1 ----

enum class Core1 : uint32_t { Starting, Idle, Calibrate, Run, Running, Plan, PlanReady, Go, Done };
std::atomic<Core1> core1{Core1::Starting};
bool exclusives_ok[2];

void setup_core(int core) {
    m33_hw->demcr |= M33_DEMCR_TRCENA_BITS;
    m33_hw->dwt_ctrl |= M33_DWT_CTRL_CYCCNTENA_BITS;
    // Claims need atomic operations that also work between cores.
    exclusives_ok[core] = m33_hw->actlr & M33_ACTLR_EXTEXCLALL_BITS;
    const uint irq = core ? DMA_IRQ_1 : DMA_IRQ_0;
    irq_set_exclusive_handler(irq, core ? dma_isr<1> : dma_isr<0>);
    irq_set_priority(irq, PICO_HIGHEST_IRQ_PRIORITY);
    irq_set_enabled(irq, true);
}

void core1_main() {
    setup_core(1);
    pools[1] = alarm_pool_create_with_unused_hardware_alarm(4);
    core1.store(Core1::Idle, std::memory_order_release);
    for (;;) {
        switch (core1.load(std::memory_order_acquire)) {
            case Core1::Calibrate:
                calibrate(1);
                core1.store(Core1::Done, std::memory_order_release);
                break;
            case Core1::Run:
                for (int i = 0; i < kAxes; ++i) if (owner(i) == 1) kick_dma(i);
                start_tick(1);
                core1.store(Core1::Running, std::memory_order_release);
                while (!running && ended == End::None) tight_loop_contents();
                spin_until_end(1);
                cancel_repeating_timer(&timers[1]);
                core1.store(Core1::Done, std::memory_order_release);
                break;
            case Core1::Plan:
                core1.store(Core1::PlanReady, std::memory_order_release);
                while (core1.load(std::memory_order_acquire) != Core1::Go) tight_loop_contents();
                plan_until_end(1);
                core1.store(Core1::Done, std::memory_order_release);
                break;
            default:
                __wfe();  // asleep, so it can't slow core 0 down
        }
    }
}

void start_core1(Core1 job) {
    core1.store(job, std::memory_order_release);
    __sev();
}

void wait_for_core1(Core1 state) {
    while (core1.load(std::memory_order_acquire) != state) tight_loop_contents();
}

// ---- Setup ----

void setup_outputs() {
    pio_set_sm_mask_enabled(out_pio, kAllSms, false);
    for (int i = 0; i < kAxes; ++i) {
        const uint step = kFirstPin + 2 * i, dir = step + 1;
        pio_sm_config c = step_axis_program_get_default_config(offset_out);
        sm_config_set_sideset_pins(&c, step);
        sm_config_set_out_pins(&c, dir, 1);
        sm_config_set_out_shift(&c, true, false, 32);
        sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
        sm_config_set_mov_status(&c, STATUS_TX_LESSTHAN, 1);
        const uint32_t pins = 1u << step | 1u << dir;
        pio_sm_set_pins_with_mask(out_pio, i, 0, pins);
        pio_sm_set_pindirs_with_mask(out_pio, i, pins, pins);
        pio_sm_init(out_pio, i, offset_out, &c);
        pio_sm_put(out_pio, i, pulse_high - 2);
        pio_sm_exec(out_pio, i, pio_encode_pull(false, true));
        pio_sm_exec(out_pio, i, pio_encode_mov(pio_isr, pio_osr));
    }
    out_pio->irq = kAllSms;
}

void setup_capture() {
    pio_set_sm_mask_enabled(count_pio, kAllSms, false);
    pio_set_sm_mask_enabled(time_pio, kAllSms, false);
    for (int i = 0; i < kAxes; ++i) {
        const uint step = kFirstPin + 2 * i;
        pio_sm_config c = edge_counter_program_get_default_config(offset_count);
        sm_config_set_in_pins(&c, step);
        pio_sm_init(count_pio, i, offset_count, &c);
        pio_sm_exec(count_pio, i, pio_encode_mov_not(pio_x, pio_null));

        pio_sm_config t = edge_times_program_get_default_config(offset_time);
        sm_config_set_jmp_pin(&t, step);
        sm_config_set_fifo_join(&t, PIO_FIFO_JOIN_RX);
        pio_sm_init(time_pio, i, offset_time + edge_times_offset_lo, &t);
        pio_sm_exec(time_pio, i, pio_encode_mov_not(pio_x, pio_null));

        // Goes around its buffer for as long as it's on.
        const int dma = outputs[i].capture_dma;
        dma_channel_abort(dma);
        dma_channel_config d = dma_channel_get_default_config(dma);
        channel_config_set_read_increment(&d, false);
        channel_config_set_write_increment(&d, true);
        channel_config_set_ring(&d, true, kCaptureBits + 2);
        channel_config_set_dreq(&d, pio_get_dreq(time_pio, i, false));
        dma_channel_configure(dma, &d, capture[i], &time_pio->rxf[i],
                              dma_encode_endless_transfer_count(), true);
    }
    // Started together, so all four use the same clock.
    pio_enable_sm_mask_in_sync(count_pio, kAllSms);
    pio_enable_sm_mask_in_sync(time_pio, kAllSms);
}

uint32_t read_edges(int i) {
    pio_sm_exec(count_pio, i, pio_encode_mov(pio_isr, pio_x));
    pio_sm_exec(count_pio, i, pio_encode_push(false, false));
    return ~pio_sm_get_blocking(count_pio, i);
}

void reset(Mode m) {
    mode = m;
    running = hold_output = sending[0] = sending[1] = false;
    ended = End::None;
    ended_axis = -1;
    for (CoreStats& s : stats) {
        const uint64_t chunk = s.chunk_cycles_x1000;
        s = {};
        s.chunk_cycles_x1000 = chunk;
    }
    for (int i = 0; i < kAxes; ++i) {
        Output& o = outputs[i];
        o.head = o.tail = o.dma_words = 0;
        o.committed = o.position = 0;
        o.hash = o.steps = o.packets = o.waits = o.dir = 0;
        o.finished = false;
        dma_channel_set_irq0_enabled(o.dma, owner(i) == 0);
        dma_channel_set_irq1_enabled(o.dma, owner(i) == 1);
    }
}

// ---- Checking, after a run ----

struct Check {
    uint32_t hash, edges, compared;
    int64_t first, earliest, latest;  // captured time - planned time
    int64_t last_edge;                // captured
};
Check checks[kAxes];

// Plans the whole job again on one core. The packets must match the ones sent. Also
// compares the captured times with them, and between axes.
void check_run(uint32_t total) {
    static int64_t at[kAxes];
    static uint32_t edge[kAxes], dir[kAxes];
    planner.begin(moves, move_count, total, config_);
    planner.set_queue(INT64_MAX / 4);
    for (int i = 0; i < kAxes; ++i) {
        const uint32_t edges = checks[i].edges;
        checks[i] = {};
        checks[i].edges = edges;
        at[i] = 0;
        edge[i] = dir[i] = 0;
    }
    while (!planner.segment_done()) {
        while (planner.work()) {}
        for (int i = 0; i < kAxes; ++i) {
            Check& c = checks[i];
            const uint32_t oldest = c.edges > kCapture ? c.edges - kCapture : 0;
            while (const MultiAxis::Packet* p = planner.next_to_send(i)) {
                if (p->count) dir[i] = p->forward;
                add_hash(c.hash, dir[i] | (p->count ? 2u | (p->count - 1) << 2 : 0u),
                         p->period - (p->count ? pulse_high + 3 : 3));
                at[i] += kOverhead;
                for (uint32_t k = 0; k < p->count; ++k) {
                    at[i] += p->period;
                    const uint32_t n = edge[i]++;
                    if (n < oldest || n >= c.edges) continue;
                    const int64_t seen = 2ll * ~capture[i][n % kCapture] + 3ll * n;
                    const int64_t delay = seen - at[i];
                    if (!c.compared++) c.first = c.earliest = c.latest = delay;
                    if (delay < c.earliest) c.earliest = delay;
                    if (delay > c.latest) c.latest = delay;
                }
                if (!p->count) at[i] += p->period;
                planner.sent(i);
            }
        }
    }
}

// ---- Commands ----

void print_stats(const char* name) {
    printf(",\"%s\":[", name);
    for (int c = 0; c < 2; ++c) {
        const CoreStats& s = stats[c];
        const double idle = s.span_cycles ? double(s.idle_chunks) * s.chunk_cycles_x1000 / 1000.0 / s.span_cycles : 1;
        printf("%s{\"load\":%.5f,\"jobs\":%lu,\"job_cycles\":%llu,\"longest_job\":%lu,\"isrs\":%lu,"
               "\"isr_cycles\":%llu,\"longest_isr\":%lu,\"ticks\":%lu,\"tick_cycles\":%llu,\"longest_tick\":%lu}",
               c ? "," : "", 1 - idle, (unsigned long)s.jobs, s.job_cycles, (unsigned long)s.longest_job,
               (unsigned long)s.isrs, s.isr_cycles, (unsigned long)s.longest_isr, (unsigned long)s.ticks,
               s.tick_cycles, (unsigned long)s.longest_tick);
    }
    printf("]");
}

void run(Mode m, uint32_t total, int64_t stop_at) {
    reset(m);
    setup_outputs();
    setup_capture();
    planner.begin(moves, move_count, total, config_);
    planner.set_queue(queue_cycles);
    for (;;) {  // fill both queues before anything starts
        bool any = false;
        while (planner.work()) any = true;
        for (int i = 0; i < kAxes; ++i) {
            const uint32_t before = outputs[i].head;
            send(i, 0);
            any = any || outputs[i].head != before;
        }
        if (!any) break;
    }
    const bool two = mode != Mode::One;
    if (two) {
        start_core1(Core1::Run);
        wait_for_core1(Core1::Running);
    }
    for (int i = 0; i < kAxes; ++i) if (owner(i) == 0) kick_dma(i);
    // An axis with packets must have one ready, or it wouldn't start with the others.
    for (int i = 0; i < kAxes; ++i) {
        while (outputs[i].packets && pio_sm_is_tx_fifo_empty(out_pio, i)) tight_loop_contents();
    }
    start_tick(0);
    uint32_t save = save_and_disable_interrupts();
    start_time = timer_now();
    pio_enable_sm_mask_in_sync(out_pio, kAllSms);
    __dmb();
    running = true;
    restore_interrupts(save);

    uint32_t stop_cycles = 0;
    int64_t stopped_at = -1, planned_stop = 0;
    if (stop_at >= 0) {
        while (ended == End::None && int64_t(timer_now() - start_time) < stop_at) tight_loop_contents();
        if (ended == End::None) {
            // Nothing can be sent while the planner takes packets back.
            hold_output = true;
            __dmb();
            while (sending[0] || sending[1]) tight_loop_contents();
            stopped_at = int64_t(timer_now() - start_time);
            planner.stop();
            stop_cycles = uint32_t(int64_t(timer_now() - start_time) - stopped_at);
            planned_stop = planner.stop_time();
            __dmb();
            hold_output = false;
        }
    }
    spin_until_end(0);
    cancel_repeating_timer(&timers[0]);
    if (two) {
        wait_for_core1(Core1::Done);
        core1.store(Core1::Idle, std::memory_order_release);
    }
    running = false;
    sleep_ms(1);
    pio_set_sm_mask_enabled(out_pio, kAllSms, false);
    for (int i = 0; i < kAxes; ++i) {
        // Aborting a channel can set its interrupt, so turn that off first.
        dma_channel_set_irq0_enabled(outputs[i].dma, false);
        dma_channel_set_irq1_enabled(outputs[i].dma, false);
        dma_channel_abort(outputs[i].dma);
        dma_hw->ints0 = dma_hw->ints1 = 1u << outputs[i].dma;
        pio_sm_set_pins_with_mask(out_pio, i, 0, 3u << (kFirstPin + 2 * i));
        checks[i] = {};
        checks[i].edges = read_edges(i);
    }
    sleep_ms(1);
    pio_set_sm_mask_enabled(time_pio, kAllSms, false);
    pio_set_sm_mask_enabled(count_pio, kAllSms, false);
    for (Output& o : outputs) dma_channel_abort(o.capture_dma);
    int64_t positions[kAxes];
    uint32_t late = 0;
    for (int i = 0; i < kAxes; ++i) {
        positions[i] = planner.position(i);
        late += planner.late_steps(i);
    }
    const End result = ended;
    const bool complete = result == End::Complete && stopped_at < 0;
    const int64_t took = int64_t(end_time - start_time);
    if (complete) check_run(total);
    int64_t base = 0;  // the shared start of both clocks, from the first axis that moved
    for (int i = kAxes - 1; i >= 0; --i) if (checks[i].compared) base = checks[i].first;

    printf("{\"type\":\"result\",\"mode\":\"%s\",\"result\":\"%s\",\"ended_axis\":%d,\"moves\":%lu,"
           "\"took_s\":%.6f,\"late\":%lu,\"stopped_ms\":%.3f,\"stop_call_us\":%.2f,\"brake_after_ms\":%.3f",
           mode_name(m), end_name(result), ended_axis, (unsigned long)total, took / 150e6,
           (unsigned long)late, stopped_at / 150e3, stop_cycles / 150.0,
           stopped_at < 0 ? 0.0 : (planned_stop - stopped_at) / 150e3);
    if (result == End::Underrun) {
        printf(",\"stop_delay_us\":%.3f", (took - outputs[ended_axis].committed) / 150.0);
    }
    print_stats("cores");
    printf(",\"axes\":[");
    for (int i = 0; i < kAxes; ++i) {
        const Output& o = outputs[i];
        const Check& c = checks[i];
        int64_t last = -1;  // the last edge, on the capture clock
        if (c.edges) last = 2ll * ~capture[i][(c.edges - 1) % kCapture] + 3ll * (c.edges - 1);
        printf("%s{\"steps\":%lu,\"edges\":%lu,\"packets\":%lu,\"waits\":%lu,\"position\":%lld,"
               "\"planned_position\":%lld,\"same_packets\":%s,\"compared\":%lu,\"earliest\":%lld,"
               "\"latest\":%lld,\"last_edge\":%lld}", i ? "," : "", (unsigned long)o.steps,
               (unsigned long)c.edges, (unsigned long)o.packets, (unsigned long)o.waits, o.position,
               positions[i], complete && c.hash == o.hash ? "true" : "false",
               (unsigned long)c.compared, c.earliest - base, c.latest - base, last);
    }
    printf("]}\n");
}

void plan(Mode m, uint32_t total) {
    reset(m);
    for (Output& o : outputs) {
        dma_channel_set_irq0_enabled(o.dma, false);
        dma_channel_set_irq1_enabled(o.dma, false);
    }
    planner.begin(moves, move_count, total, config_);
    planner.set_queue(INT64_MAX / 4);
    const bool two = mode != Mode::One;
    if (two) {
        start_core1(Core1::Plan);
        wait_for_core1(Core1::PlanReady);
    }
    const uint64_t start = timer_now();
    if (two) core1.store(Core1::Go, std::memory_order_release);
    plan_until_end(0);
    if (two) wait_for_core1(Core1::Done);
    const uint64_t took = timer_now() - start;
    if (two) core1.store(Core1::Idle, std::memory_order_release);
    printf("{\"type\":\"plan\",\"mode\":\"%s\",\"moves\":%lu,\"cycles\":%llu", mode_name(m),
           (unsigned long)total, took);
    print_stats("cores");
    printf(",\"axes\":[");
    for (int i = 0; i < kAxes; ++i) {
        const Output& o = outputs[i];
        printf("%s{\"steps\":%lu,\"packets\":%lu,\"waits\":%lu,\"hash\":%lu}", i ? "," : "",
               (unsigned long)o.steps, (unsigned long)o.packets, (unsigned long)o.waits, (unsigned long)o.hash);
    }
    printf("]}\n");
}

void handle(char* line) {
    const char* cmd = strtok(line, " ");
    if (!cmd) return;
    const char* args[50];
    int n = 0;
    while (n < 50 && (args[n] = strtok(nullptr, " "))) ++n;
    const auto number = [&](int i) { return strtod(args[i], nullptr); };
    const auto error = [](const char* text) { printf("{\"type\":\"error\",\"message\":\"%s\"}\n", text); };
    const bool has_mode = n > 0 && (!strcmp(args[0], "one") || !strcmp(args[0], "fixed") || !strcmp(args[0], "dynamic"));
    const Mode m = !has_mode || args[0][0] == 'o' ? Mode::One : args[0][0] == 'f' ? Mode::Fixed : Mode::Dynamic;
    const bool job = has_mode && n >= 2 && move_count && number(1) >= 1 && number(1) < 1e9;

    if (!strcmp(cmd, "status")) {
        printf("{\"type\":\"status\",\"firmware\":\"multi_bench\",\"driver_off\":%s,\"moves\":%lu,"
               "\"atomics_ok\":%s,\"planner_bytes\":%u}\n",
               gpio_get(config::kEnablePin) ? "true" : "false", (unsigned long)move_count,
               exclusives_ok[0] && exclusives_ok[1] ? "true" : "false", unsigned(sizeof planner));
    } else if (!strcmp(cmd, "clear")) {
        move_count = 0;
        printf("{\"type\":\"ok\"}\n");
    } else if (!strcmp(cmd, "m") && n > 0 && n % 5 == 0) {  // DX DY DZ DE SPEED ...
        if (move_count + n / 5 > kMaxMoves) return error("too many moves");
        for (int i = 0; i < n; i += 5) {
            moves[move_count++] = {{float(number(i)), float(number(i + 1)), float(number(i + 2)),
                                    float(number(i + 3))}, float(number(i + 4))};
        }
        printf("{\"type\":\"ok\"}\n");
    } else if (!strcmp(cmd, "cfg") && n == 4) {  // accel, corner speed, limit us, queue us
        const double accel = number(0), corner = number(1), limit = number(2), queue = number(3);
        if (!(accel > 0 && corner >= 0 && limit >= 0 && limit <= 100 && queue >= 10000 && queue <= 1e6)) {
            return error("bad config");
        }
        config_.accel = accel;
        config_.corner_speed = corner;
        config_.tolerance = limit * 150;
        config_.max_count = 65535;
        queue_cycles = int64_t(queue * 150);
        printf("{\"type\":\"ok\"}\n");
    } else if (!strcmp(cmd, "pulse") && n == 2) {  // HIGH and MIN_GAP in cycles. Normal: 450 900
        const double high = number(0), gap = number(1);
        if (!(high >= 20 && high <= kNormalHigh && gap >= high + 20 && gap <= 100000)) return error("bad pulse");
        pulse_high = uint32_t(high);
        config_.min_gap = std::floor(gap);
        printf("{\"type\":\"ok\"}\n");
    } else if (!strcmp(cmd, "calibrate") && n == 0) {
        start_core1(Core1::Calibrate);
        calibrate(0);
        wait_for_core1(Core1::Done);
        core1.store(Core1::Idle, std::memory_order_release);
        printf("{\"type\":\"calibrate\",\"chunk_cycles\":[%.3f,%.3f]}\n",
               stats[0].chunk_cycles_x1000 / 1000.0, stats[1].chunk_cycles_x1000 / 1000.0);
    } else if (!strcmp(cmd, "plan") && job && n == 2) {
        plan(m, uint32_t(number(1)));
    } else if (!strcmp(cmd, "run") && job && (n == 2 || (n == 3 && number(2) >= 0))) {
        run(m, uint32_t(number(1)), n == 3 ? int64_t(number(2) * 150000) : -1);
    } else if (!strcmp(cmd, "starve") && job && n == 4 && number(2) >= 0 && number(2) < kAxes && number(3) >= 0) {
        starve_at = int64_t(number(3) * 150000);
        starve_axis = int(number(2));
        run(m, uint32_t(number(1)), -1);
        starve_axis = -1;
    } else {
        error("status | calibrate | clear | m DX DY DZ DE SPEED ... | cfg ACCEL CORNER LIMIT_US QUEUE_US | pulse HIGH MIN_GAP | "
              "plan MODE MOVES | run MODE MOVES [STOP_MS] | starve MODE MOVES AXIS MS  (MODE: one, fixed, dynamic)");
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
    timer1_hw->source = TIMER_SOURCE_CLK_SYS_VALUE_CLK_SYS;  // count at 150 MHz

    for (PIO pio : {out_pio, count_pio, time_pio}) pio_claim_sm_mask(pio, kAllSms);
    offset_out = pio_add_program(out_pio, &step_axis_program);
    offset_count = pio_add_program(count_pio, &edge_counter_program);
    offset_time = pio_add_program(time_pio, &edge_times_program);
    setup_outputs();
    for (uint pin = kFirstPin; pin < kFirstPin + 2 * kAxes; ++pin) pio_gpio_init(out_pio, pin);
    for (int i = 0; i < kAxes; ++i) {
        Output& o = outputs[i];
        o.dma = dma_claim_unused_channel(true);
        o.capture_dma = dma_claim_unused_channel(true);
        dma_channel_config d = dma_channel_get_default_config(o.dma);
        channel_config_set_dreq(&d, pio_get_dreq(out_pio, i, true));
        dma_channel_configure(o.dma, &d, &out_pio->txf[i], nullptr, 0, false);
        pio_set_irq0_source_enabled(out_pio, pio_interrupt_source_t(pis_interrupt0 + i), true);
    }
    ended = End::Complete;  // nothing is running
    setup_core(0);
    irq_set_exclusive_handler(PIO0_IRQ_0, empty_isr);
    irq_set_priority(PIO0_IRQ_0, PICO_HIGHEST_IRQ_PRIORITY);
    irq_set_enabled(PIO0_IRQ_0, true);
    pools[0] = alarm_pool_get_default();

    static uint32_t core1_stack[1024];
    multicore_launch_core1_with_stack(core1_main, core1_stack, sizeof core1_stack);
    wait_for_core1(Core1::Idle);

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
