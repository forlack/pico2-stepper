# Architecture

## Motor firmware (`cpp/src`): what runs the motor today

    USB commands -> planner -> 128-packet RAM ring -> DMA -> PIO -> STEP

- `planner.cpp`: ramps for one move at a time. Each packet (batch) has a step count and
  one period, and aims for `batch_us` (2 ms by default, 0.5-100 ms allowed).
- `merged_packer.cpp`: **A2, off by default** (`set a2 1`). It plans one move at a time
  and keeps each step within `limit_us` or half a step gap, whichever is smaller. Packets
  can cross from a ramp into constant speed and last up to 3 ms, which keeps Stop fast. `batch_us` isn't used.
  Stop replans the ramp-down from the last packed step. It's a copy of the benchmark's
  A2 with a few changes, listed in `RESULTS_A2_MOTOR.md`.
- `pio_batch_stepper.cpp`: an absolute-schedule 1 ms SDK timer refills the ring. DMA is
  started from an interrupt, and both have the same priority. A second PIO state machine
  counts edges on the real STEP pin.
- `stepper.pio`: `step_batch` makes the pulses, waiting **after** each step. Period =
  H + L + 5 cycles, plus 3 cycles per packet. A2 uses `step_before`, which has the same
  timing but waits **before** each step. Each move picks its program. `step_fast` is for benchmarks only.
- Pulses are 3 us high and at least 3 us low. Speed is limited to 150,000 microsteps/s.
- DIR changes only while PIO is idle. Moves don't join: each one ramps down at its end.
- `main.cpp`: text commands in, one JSON object per line out. Speeds are in microsteps/s.
  `cpp/dashboard.py` (Tkinter) converts RPM to microsteps/s.
- `stop` ramps down after the queued packets. `abort` stops pulses at once and leaves the
  driver on. An underrun stops the move and marks the position uncertain.
- Moves need an enabled driver or dry run. Benchmark options only work in dry run, and
  every normal move switches back to the normal PIO program and pulses.

## Benchmark firmware (`cpp/abc`): separate, and the driver is always off

It runs from RAM at 150 MHz. Everything runs on core 0, except **A+ and A2+**. Those do
look-ahead on core 0, and packing, refills and the DMA interrupt on core 1. Spans pass
between them through `SpanQueue`. It plans X/Y paths but **outputs X only**.

    moves -> MotionSource (look-ahead) -> Span (steps in one phase) -> Packer -> queue -> output

- `MotionSource`: 256-move window, 64 finalized at a time, and Klipper's junction
  deviation formula for corners. The known window always ends at a stop. The result
  depends only on the moves, not on when it runs. Phases use float for moves up to 2,000
  microsteps and double for longer ones.
- `Span::time(i)`: the ideal time of a step. Short phases use float. Slowing down is
  worked out backwards from the end, so it stays accurate near a stop. Steps happen at
  half-microstep crossings.
- `main.cpp`: a 1 ms refill at default priority, with the DMA and step interrupts at the
  highest. It targets 20 ms of queued motion. Edge times and counts come from the second
  PIO block. DIR is queued with the steps. PIO waits **before** each step in A, A2 and C, so
  DIR gets setup time. **DIR timing has never been measured.**

| Version | Packet | Packing (`motion.cpp`) | Output |
|---|---|---|---|
| A | dir, count, period (2 words) | `next_linear`, ends with each phase | DMA + PIO `abc_batch` |
| **A2** | **same as A** | **`next_merged`, can cover several moves** | **same as A** |
| B | interval/add/count, 64-bit | `next_quad`, ends with each phase | TIMER1 interrupt per step |
| C | same as B, sent as one delay per step | `next_quad` | DMA + PIO `abc_delay` |
| D | interval/add/count, 12 bytes | `next_int`, Klipper-style | CYCCNT + SysTick interrupt per step |

### How A2 packs steps

Let `base` be the last scheduled step plus the 4-cycle packet overhead. For step k of a
packet, at ideal time t_k with error limit e, a whole-number period P must satisfy:

    (t_k - e - base) / k  <=  P  <=  (t_k + e - base) / k

1. Keep the range of P that works for **every step so far** (`Periods`). It multiplies to
   see whether a bound changes, and divides only if it does.
2. **Constant speed:** errors change in a straight line, so only the first and last steps
   matter. It works out directly how far the packet can go.
3. **Ramps:** it adds pieces that are nearly straight (bend up to 1/4 of the limit), takes
   the bend off the limit, and halves pieces that don't fit. It stops when a piece is
   under 1/8 of the packet.
4. A packet ends when no P fits, the direction changes, it reaches `max_count`, or the next
   step is more than 3 ms after `base`. It also takes at most 128 new spans, so two cores
   always make the same packets as one. One gap can still be longer than 3 ms.
5. P is chosen to land the last step as close as possible to its ideal time. The next
   packet starts from the real scheduled time, so errors don't build up.
6. If it falls behind, `catch_up()` uses bigger packets, because the packet overhead can
   stop one-step packets from ever catching up.

One A2 packet always has **one speed**. Ramps become small speed jumps between packets.

### The timing limit

- The default for A2 tests is **10 us early or late**. With `half_gap_limit` on, it is also
  capped at half the step gap (active above 50,000 steps/s at 10 us).
- A, B and C check only some steps per packet, so they can go slightly over.
- D is like Klipper: steps may be early, but not late. Klipper uses 25 us. This comes from
  **packing**. **Jitter** is separate: how far a real pulse is from its scheduled time.

### D

`load_times()` collects up to 1,024 step times in one direction, across moves. `reach()`
finds how many fit with one `add`. `next_int()` narrows `add` using the steps that conflict.
It's our own code, not a copy of Klipper's GPL code. Finding every step time is slow, but
`add` can follow changing speeds. `cpp/abc/tools/klipper_ref/` compares it with Klipper.
