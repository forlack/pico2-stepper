# Architecture

## Motor firmware (`boards/pico/src`): what runs the motor today

    USB commands -> planner -> 128-packet RAM ring -> DMA -> PIO -> STEP

- `planner.cpp`: ramps for one move at a time. Each packet (batch) has a step count and
  one period, and aims for `batch_us` (2 ms by default, 0.5-100 ms allowed).
- `merged_packer.cpp`: **A2, off by default** (`set a2 1`). It plans one move at a time
  and keeps each step within `limit_us` or half a step gap, whichever is smaller. Packets
  can cross from a ramp into constant speed and last up to 10 ms. `batch_us` isn't used.
  **Dynamic cap:** a packet is only sent to DMA and PIO when less than 5 ms of motion is
  left there. Stop rewinds to the first unsent packet and ramps down from there. It's a separate
  version of A2 that uses doubles. Joined moves use the shared one in `core/motion`.
- `pio_batch_stepper.cpp`: an absolute-schedule 1 ms SDK timer refills the ring. DMA is
  started from an interrupt, and both have the same priority. A second PIO state machine
  counts edges on the real STEP pin.
- `stepper.pio`: `step_batch` makes the pulses, waiting **after** each step. Period =
  H + L + 5 cycles, plus 3 cycles per packet. A2 uses `step_before`, which has the same
  timing but waits **before** each step. Each move picks its program. `step_fast` is for benchmarks only.
- Pulses are 3 us high and at least 3 us low. Speed is limited to 150,000 microsteps/s.
- DIR changes only while PIO is idle. Moves don't join: each one ramps down at its end.
- `main.cpp`: text commands in, one JSON object per line out. Speeds are in microsteps/s.
  `host/dashboard.py` (Tkinter) converts RPM to microsteps/s.
- `stop` ramps down after the queued packets. `abort` stops pulses at once and leaves the
  driver on. An underrun stops the move and marks the position uncertain.
- Moves need an enabled driver or dry run. Benchmark options only work in dry run, and
  every normal move switches back to the normal PIO program and pulses.

- It runs from RAM. A2 refills stop planning after 500 us, and also do the DMA interrupt's
  work. Otherwise back-to-back refills can hold up that interrupt, and output runs dry.

### Joined moves (one axis)

    join begin, j STEPS SPEED ..., join end
    USB -> MotionSource (look-ahead) -> SpanQueue -> A2Packer -> RAM ring -> DMA -> PIO

- `core/motion` is **shared with the benchmark**: `path.cpp` has look-ahead and the span
  queue, and `a2_packer.cpp` has A2 packing and `StopRamp`.
- `src/path_planner.cpp` joins them and has no hardware code. Moves are whole microsteps. A
  move is only fixed when its steps are needed, so later moves can still join it.
- **The newest known move always ends in a stop.** If moves arrive late, the motor stops
  smoothly. A **segment** is motion from rest to rest. The next one starts once output has
  finished and the queue is full, 100 ms have passed since the first move arrived, or
  `join end` was sent. Output waits for a full queue or
  a fully planned segment.
- **Stop** takes back unsent packets and uses the state saved before the first of them
  (`Mark`). It brakes in the current direction without using look-ahead. There's always
  room, because the original plan stops before any reversal. **This only works for one axis.**
- `step_joined` puts DIR in each packet. DIR is given back to the CPU **as soon as joined
  moves end**, or an old level could send the next single move the wrong way. The pulse
  counter is now on `pio1`, which made room for this program.
- The Pico counts pulses, not direction. It records each change of direction as packets
  are sent (`turns_`), so the position is right through reversals, Stop and Abort.
- **Two cores (`set cores 2`, off by default):** core 0 does USB and look-ahead. Core 1 does
  packing, refills and the DMA interrupt (`DMA_IRQ_1`). Commands stay on core 0.
  - `MotionLock` keeps out the other core, as well as interrupts. **Never take it twice.**
  - `feed_ahead()` runs on core 0 **without the lock**. Stop, errors and new segments call
    `pause_feeding()` before they change look-ahead's data.
  - Core 1 waits (`can_pack()`) until look-ahead is far enough ahead.
- If no command arrives for 1 second, it brakes to a stop (`host_timeout`). This includes
  while it waits for moves, but not single moves.

### G-code (`host/gcode.py`, `host/dashboard.py`; on the board: see the core section)

- `gcode.py` turns text into jobs: joined moves in whole microsteps, each followed by a
  pause. It works from exact positions, so rounding never adds up. Any line it can't
  follow is an error. **X only** skips other axes, M codes and `$` commands, and counts them.
- The dashboard sends moves back to back, but never more than the Pico has room for. It
  asks for the position before each run. Its acceleration goes with `join begin`, so it
  doesn't change the single-move setting. **G-code can't turn the driver on.**
- **Test run** uses dry run. When it ends, the Pico's position count goes back to what it
  was. Without that, the next real move could go the wrong way.

### ULN2003 driver (28BYJ-48)

- `driver a4988` or `driver uln2003 half|full` (driver off, not moving) unloads one
  driver's PIO programs and loads the other's. pio0 keeps the same state machine and DMA.
- `uln_step` uses no STEP or DIR pins. ISR holds the 8 coil patterns, and each step rotates
  it with `in isr, 4` (forward) or `in isr, 28` (back), then `mov pins, isr` drives
  IN1-IN4 on GP6-GP9. Every packet carries its direction, as joined moves do. Its timing
  is the same as `step_before`, but with a 6-cycle period overhead and 5 cycles per packet.
- Each step sets IRQ 0, and `step_counter` on the same PIO counts them, in place of the edge
  counter. On enable, after an abort, and after dry run, the pattern is set again from the
  counted position, so the coils always match it.
- Driver off or dry run: IN1-IN4 go back to plain low outputs, so the coils are off.

### X/Y mode (`src/xy_stepper.*`): two motors on one path

- `axes x ... y ...` (from the dashboard's config file) sets the one-motor driver to
  `None`, which unloads its PIO programs. Each axis then loads its own driver's programs:
  `xy_uln` and `step_counter`, or `xy_step` and `edge_counter`. X is on pio0 and Y on
  pio1, whichever drivers they are. `axes` with only X loads the one-motor driver again.
- Pins come from `AxisConfig` (`src/machine.*`), which parses and checks `axes` and is
  tested on the PC. The saved config (`src/saved_config.*`, also tested on the PC) is one
  record in the last flash sector: the `axes` words, the config text and a CRC-32.
  `main.cpp` applies the words at startup. `cfg save` writes the sector through
  `flash_safe_execute`, which pauses core 1 (set up with `flash_safe_execute_core_init`) and
  turns interrupts off for the ~50 ms erase, so it's refused unless stopped with the driver
  off. `rev` is applied in `main.cpp`: it negates that axis's moves and
  positions, so the drivers never see it.
- It uses `MultiAxis` from `core/motion`, live, with two axes. Each packet carries a step
  bit, so an idle axis gets wait packets and keeps time with the other. Both programs
  have a 7-cycle packet overhead, so one planner serves both.
- **Axes with different microsteps per mm:** `MotionConfig::weight` scales each axis in
  the path length and corners only. Moves stay in each axis's own whole microsteps.
- Each segment plans its first queue, then sends 5 ms to DMA and starts both state
  machines on the same cycle (`pio_enable_sm_multi_mask_in_sync`, across pio0 and pio1).
- Everything is on core 0: a 1 ms timer plans, packs and sends, and `DMA_IRQ_2` (highest
  priority) keeps DMA going. Commands turn interrupts off briefly instead of a lock.
- An axis that stalls before it has finished is an underrun, and both stop at once. Stop
  takes back unsent packets and brakes both along the path (`MultiAxis::stop`).
- Positions come from counted steps, as in the one-motor driver.

## The motion-controller core: shared by every board

    machine config (host/machine.py on the PC; core/machine/machine.* on the board: the `axes` words)
      -> G-code: core/motion/gcode.* (C++ port of host/gcode.py, checked against it)
      -> kinematics hook: core/motion/kinematics.hpp (Cartesian, or the wall plotter in
         core/motion/wall_plotter.*, chosen by the config; lines cut into at most 126 pieces)
      -> core/motion/gcode_runner.*: lines in, a move queue, pauses and pen changes, out to a
         JoinedOutput. A pen change (Z, M3/M4/M5 with [pen]) ends the joined moves, waits for the
         motors to stop, moves the servo (Platform::servo_*), then waits its move_time
      -> the board's joined-move planner -> step output

| Board | Step output | Code |
|---|---|---|
| Pico 2 | PIO and DMA, A2 packets | `boards/pico/src/main.cpp`, `pio_batch_stepper.*`, `xy_stepper.*` |
| ESP32 | D: a timer interrupt per step, playing the same `MultiAxis` packets | `core/control/timer_stepper.*`, `core/control/controller.*`, `boards/esp32/src/main.cpp` |
| PC simulator | The ESP32's core with a real-time "interrupt" and a pin log | `host/sim/sim_board.cpp` |

- **Plain C++, tested on the PC:** everything in `core/`: `motion/` (planner, packers, G-code,
  runner), `machine/` (config, saved config) and `control/`. Only `boards/pico/src/`, and
  `boards/esp32/src/main.cpp` touch hardware. `core/control/platform.hpp` is everything a board without
  PIO provides: pins, a timer that calls back at a set time, a lock, storage and serial.
- **One protocol.** The Pico firmware and `core/control/controller.*` answer the same commands, so
  the dashboard doesn't care which board it has. The Pico's command code is still its own
  (`boards/pico/src/main.cpp`, with benchmarks the ESP32 lacks); `host/tests/sim_test.py` covers the
  ESP32's, the dashboard test's fake Pico covers what the dashboard expects. Joining the
  two command layers is a possible later step.
- **The config says nothing about the board.** The board reports its name in `params`,
  and the dashboard and firmware check pins with that board's rules (`BOARDS` in
  `machine.py`, `machine::set_board`). The `axes` words carry steps per turn, mm per turn
  and the limits, so the board can run G-code without the PC knowing more.
- **D on the ESP32:** `MultiAxis` plans joined moves and packs each axis into packets, as
  on the Pico, but with no packet overhead and a 10 MHz clock. `poll()` keeps up to
  `commit_us` (100 ms; `set commit_us`) of packets in a 256-packet ring per axis, so a slow
  G-code parse can't run them dry; Stop and feed hold brake after it, and can take back
  anything not yet there. The G-code runner calls `keep_fed()` (a `poll()`) about every
  millisecond while a long line's pieces are queued, C1 binary batches get 1 ms of draining per
  loop, and if the rings run dry anyway the runner stops with "the motors ran out of steps
  (underrun)" instead of carrying on. The timer
  interrupt makes each step at its time (`when + period * k`), arms the next, and moves to
  the next packet. A ULN2003 step writes a coil pattern to its four pins at once.

## Benchmark firmware (`boards/pico/abc`): separate, and the driver is always off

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
| **A2** | **same as A** | **`A2Packer` in `core/motion`, can cover several moves** | **same as A** |
| B | interval/add/count, 64-bit | `next_quad`, ends with each phase | TIMER1 interrupt per step |
| C | same as B, sent as one delay per step | `next_quad` | DMA + PIO `abc_delay` |
| D | interval/add/count, 12 bytes | `next_int`, Klipper-style | CYCCNT + SysTick interrupt per step |

## Several axes (`core/motion/multi_axis.*`, `boards/pico/multi`)

X/Y mode in the motor firmware uses this (see above).

- One look-ahead fills one queue of planned moves, which every axis reads. Each axis packs
  its own steps. Idle axes get wait packets of up to 10 ms.
- Look-ahead and each axis's packing are jobs (up to 8 moves or 4 packets) that one core
  claims at a time. In dynamic, either core takes any job, usually for the axis with the
  least packed. Each axis's DMA interrupt stays on one core.
- A packet only uses moves that start within 12 ms, and at most 128 new ones. An axis ends
  when the path ends inside that window. Neither depends on which core does the work.
- Stop pauses jobs and output, takes back unsent packets, and brakes every axis along the
  path from one time, just after everything already sent.
- `boards/pico/multi` starts all four axes on the same cycle. If PIO has no packet to start, it
  raises an interrupt. Unless that axis has finished, one write stops all four.
- `host/tests/multi_test.cpp` checks this on the PC, including live moves and threads.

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
   step is more than 10 ms after `base`. It also takes at most 128 new spans, so two cores
   always make the same packets as one. One gap can still be longer than 10 ms.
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
`add` can follow changing speeds. `boards/pico/abc/tools/klipper_ref/` compares it with Klipper.

## Repo layout (moved from AGENTS.md, 2026-12-15)

    core/          plain C++ shared by every board: motion/ (G-code, planner, packers,
                   kinematics), control/ (command layer, step timer D), machine/ (config)
    boards/pico/   Pico 2 firmware (PIO and DMA), plus abc/ and multi/ benchmark firmware
    boards/esp32/  ESP32 firmware (PlatformIO, ESP-IDF)
    host/          Python diagnostics and tests: Tkinter dashboard, gcode.py, machine.py,
                   PC tests (test.sh), simulated board (sim/sim_board.cpp)
    config/        Klipper-style machine configs (*.cfg)
    web/           the user-facing app (so far the linkage simulator and its kinematics)
    machines/      one folder per machine: its .cfg and hardware docs (wall-plotter/)

- Everything in `core/` is plain C++ shared by every board. `boards/*/` is the only code that
  touches hardware. A board added later is a new `boards/` folder on top of `core/`.
- Dated notes, benchmark RESULTS files and old commits use the paths from before
  2026-12-15 (`cpp/motion` = `core/motion`, `cpp/core` = `core/control`, `cpp/src` =
  `boards/pico/src` or `core/machine`, `cpp/tests` = `host/tests`, `esp32/` = `boards/esp32/`).
  `git log --follow` finds a file's history across the move.

## Config storage and X/Y mode (moved from AGENTS.md, 2026-12-15)

- Drivers, pins and limits come from a Klipper-style config (`config/*.cfg`, parsed
  only by `host/machine.py`). The board keeps the text and the `axes` words (Pico: last flash
  sector; ESP32: NVS) and applies them at startup. The dashboard reads it on connect and
  edits it (Edit config…). The config has no board: the board reports it in `params`, and
  pins are checked with its rules (`esp32-*.cfg` examples are for the ESP32). With nothing
  saved, a reset Pico starts with the A4988 on GP2-GP4 and an ESP32 with no machine.
  `driver ...` and `xy on|off` are Pico shortcuts for its default pins.
- X/Y mode (`boards/pico/src/xy_stepper.*`) is on when the config has `[stepper_y]`. Each axis is an
  A4988 or a ULN2003. Joined moves only, `j DX DY SPEED`, with speeds along the path in
  X microsteps. Only xy-byj.cfg has run on motors.
