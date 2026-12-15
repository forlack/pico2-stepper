# Roadmap

**Done (2026-12-01):** Git, A2 in the motor firmware and dashboard, faster look-ahead, the
dynamic cap, joined moves, two cores for them (an option) and **G-code in the dashboard**. Keep results and summaries short.

## One motor: where it stands

Normal packing, A2, G-code and both core settings have run on a motor and work. The detailed
comparisons below haven't been done yet.

**Several axes (done as a PC simulation and a Pico benchmark).** Results are in
`RESULTS_MULTI.md`. If they build a multi-axis machine, use **dynamic** cores. Still needed:
put the planner in the motor firmware, stream live moves to it over USB, cap planning time
so USB keeps working, and test more drivers. Smaller jobs than 4 packets may also help.

## If this goes further (ideas only)

From a quick web search on 2026-12-01, not a full review. **Not proven to be new.**
- **Not new:** PIO and DMA step pulses (FastAccelStepper, smartStepper, grblHAL's RP2040
  port uses PIO), starting axes together (smartStepper), and step compression (Klipper).
- **Found nothing like:** evenly spaced PIO packets that cover several moves with every step
  inside a set limit, plus claimed jobs that make the same packets on either core, plus a
  Stop that takes back unsent packets. Read those projects' code before claiming it's new.
- **Best fit:** a small open-source RP2350 motion library, or the step-timing test on its own:
  a second Pico that records another controller's STEP pins and compares them with a plan.
  Today's test runs on the same Pico and needs our planner, so this would be new work.
- **First:** show that it helps on real motors (A vs A2 noise, stalls and lost steps), and
  compare it with existing firmware on the same board. It needs a license before sharing.

## Motion controller plan (agreed 2026-12-14)

This project is the motion controller: config, G-code, planner and step generation. Machines
such as the wall plotter are separate projects that use it and add their own kinematics, UI
and hardware. The user tests on an ESP32 when these are done; until then, test and simulate
on the PC. Steps, in this order. **Status (2026-12-14):** 1-3 are built and pass every PC
test, including the end-to-end test on a simulated ESP32 (`cpp/tests/sim_test.py`). The
ESP32 firmware builds but **hasn't run on a real ESP32**, and the Pico's `gcode` command
hasn't run on the Pico. 4 and 5 aren't started.

1. **G-code in C++.** Port `cpp/gcode.py` to a plain C++ library (like `machine.cpp`),
   tested on the PC and built for the Pico and the ESP32. The board then parses G-code
   itself, so a plot can run without a PC.
   - **Done:** `motion/gcode.*`, checked against `gcode.py` by `tests/gcode_cross_test.py`.
     Limits are in the config, in mm, as Klipper: `[printer]` `max_velocity`, `max_accel`,
     `square_corner_velocity`, and per stepper `rotation_distance` and optional own limits.
     The board runs it with `gcode begin` / `g LINE` / `gcode end` (`motion/gcode_runner.*`).
   - **Later:** per-move acceleration for per-axis limits (one path value now, the
     smallest), and arcs (G2/G3), which Inkscape output often uses.
2. **A kinematics hook** between the parser and the planner, as in FluidNC. Cartesian X/Y is
   built in (each axis: mm / rotation_distance × steps per turn). A machine project adds its
   own, such as the wall plotter's cord lengths, cutting lines into short segments first.
   **Done:** `motion/kinematics.hpp`, tested with a two-cord example. The config names it
   (`kinematics: cartesian`). A line that makes more than 128 segments is refused for now.
3. **The ESP32 build, with D** (see "Other boards" below), including unipolar coil switching
   from the step timer. It speaks the same commands as the Pico, so the dashboard works
   with either. **Done:** `esp32/` (PlatformIO, ESP-IDF) on `core/`; see `esp32/README.md`.
   ULN2003 pins can be any four free pins. Next: the user's test with one 28BYJ-48.
4. **Run from a file stored on the board,** as FluidNC's `$LocalFS/Run` does. The dashboard
   uploads it and becomes the control panel.
5. **G-code over WiFi** (ESP32), streamed like a FluidNC sender (send a line, wait for `ok`)
   or uploaded as a file, as the user does with FluidNC today.

Plotter notes kept for that project: about 0.5 A at 5 V for both motors holding in full step
plus the board (estimate, not measured), the motors hold the whole time, and a pen-lift
servo needs one more pin.

## FluidNC: what we learned (from its source, 2026-12-14)

FluidNC is Grbl-based ESP32 CNC firmware. Read from github.com/bdring/FluidNC (main
branch); its wiki was unreachable, so none of this is from its docs.
- **Unipolar motors are supported:** motor type `unipolar` with `phase0_pin`..`phase3_pin`
  (phase0 = IN1 on a ULN2003) and `half_step` (default true). Pins must be plain GPIOs. The
  driver gives the shared step engine a "do one step" function (`isr_step_fn`) that
  switches coils, instead of a STEP pin. It can't home. Not confirmed: which step engines
  (`TIMED`, `RMT`, I2S, `PIO_ENGINE`) it works with, and its top step rate.
- **WallPlotter kinematics:** `left_axis`, `right_axis`, anchor X/Y for each side and
  `segment_length` (default 10 mm). Lines are cut into segments, and each segment end
  becomes two cord lengths (the left motor runs reversed). No homing: the pen must be at
  0,0 at startup. Little checking (a "KNOWN ISSUE" comment about bad axis numbers), and a
  forum report of `steps_per_mm` having no effect went unanswered.
- **Running without a sender:** `$SD/Run=` and `$LocalFS/Run=` (internal flash) run a stored
  file as a job; it refuses in an alarm state. Upload with XModem (`$XR`) or the web page.
- **Streaming:** the board parses G-code (`GCode.cpp`) and plans ahead; a sender waits for
  `ok` after each line. That's all a sender is needed for, plus jogging and overrides.
- **Worth copying:** kinematics as a pluggable conversion, each motor driver as a small
  step function under one shared step engine, stored files as well as streaming, and
  refusing to run in an alarm state. **To do better:** checking the config, and homing.
- Not confirmed: its planner and receive buffer sizes (Grbl's planner holds 16 moves),
  and ESP32-C3/S3 support.

## Other boards

Support boards other than the Pico, for example the ESP32, which has no PIO. **Why:** WiFi.
The Picos used here have none. (The Pico 2 W has WiFi and keeps PIO, so it is the other way to
get it.) An RP2040 board (Pico W) would
be slow, because it has no FPU and the planner uses `double`. The planner in
`cpp/motion/` is plain C++. The step output (PIO and DMA) is the part to replace for each board.
For the ESP32 the plan is D, the Klipper-style method already tested on the Pico:
interval/add/count packets and a timer interrupt per step.

- **Move the D packer into the shared code first.** `next_int` is still in
  `cpp/abc/motion.cpp`, not in `cpp/motion/`.
- **D has only run in the benchmark firmware.** Its packet counts and speed were measured
  there. It hasn't driven a motor or run with X/Y.
- **The timer is Cortex-M specific.** On the Pico, D uses CYCCNT and SysTick. The ESP32
  version needs its own hardware timer (gptimer).
- **Use both cores.** One core runs only D's step interrupt; USB and planning run on the
  other.
- **The config file is shared.** A `[board]` field was discussed but not decided: the
  firmware build already fixes the board and step method.

**Unipolar motors (28BYJ-48 on a ULN2003).** Use the same D timer. On each step, the interrupt
moves to the next coil pattern instead of pulsing STEP. It uses the same half-step
or full-step coil tables as the Pico (`kHalfStepCoils`, `kFullStepCoils`).
- **Set all 4 coil pins with one write.** Separate pin writes leave brief wrong patterns
  between them. Put IN1-IN4 on GPIO 0-31 so one register holds them. Write that register
  once from the interrupt (read, change the 4 bits, write). Nothing else may write those
  outputs. On the S2, S3 and C3, the dedicated-GPIO bundle does this in one instruction.
- **The load is light.** The unipolar 28BYJ-48 here tops out near 30 RPM, about 2,000
  half-steps/s, far below D's speed on the Pico.
- Not checked on an ESP32 yet. This is the plan, not a result.

## PC only

These need no Pico. CPU cycle counts do, so PC tests can show packet counts, timing error, correctness and whether it builds, **but not Pico speed**.

1. **Cheaper A2 for single moves.** It still uses double math for every step time (4,200-6,800
   cycles per packet at 10 us). Joined moves use the faster shared code, so maybe move
   single moves to it too.
2. **Remove back-and-forth step pairs.** Crossing half a microstep and reversing makes two
   opposite steps that can be too close together, so one is late.
3. **Fewer packets on reversals and slow ramps.** Possible: an optional `add` for A2.
4. **Try pressure advance and input shaping on the PC.** Change the planned motion, then
   compare A2 and D at 5, 10 and 25 us.
5. **A longer look-ahead window (recommended for one motor).** 256 moves isn't enough for very short moves at high
   speed (see `RESULTS_JOINED.md`).

## Needs the Pico, with the driver off

Follow the wiring notes in `cpp/README.md`, and keep motor power off when flashing.

- Force an underrun with A2 in the motor firmware. This hasn't been tested.
- Run `quick` after each A2 change. It needs STEP unplugged. `tools/plan_cost.py` gives
  planning cycles per move, with normal pulses.
- Measure USB load and DIR timing.

## Needs someone at the motor

- Identify the driver chip.
- Mount the motor properly, then compare the current packing with A2 at 2, 5, 10 and 25 us.
  Use the same mount, speed, acceleration and distance, with several runs each. If 5 us
  costs about the same and runs smoother, use it.
- Compare a solid mount with a rubber damper, and note when any stall happens.
