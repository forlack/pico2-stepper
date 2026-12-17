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

This project is the motion controller: config, G-code, planner and step generation.
(Since 2026-12-15 machines live here too, under `machines/`: see "Motion platform plan".)
Steps, in this order. **Status (2026-12-15):** 1-3 are built and pass every PC
test, including the end-to-end test on a simulated ESP32 (`host/tests/sim_test.py`). The
ESP32 runs one 28BYJ-48 on real hardware (`boards/esp32/README.md`); X/Y and the A4988 haven't run
on it. The Pico's `gcode` command hasn't run on the Pico. 4 and 5 aren't started.

1. **G-code in C++.** Port `host/gcode.py` to a plain C++ library (like `machine.cpp`),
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
   with either. **Done:** `boards/esp32/` (PlatformIO, ESP-IDF) on `core/`; see `boards/esp32/README.md`.
   ULN2003 pins can be any four free pins. Next: the user's test with one 28BYJ-48.
4. **Run from a file stored on the board,** as FluidNC's `$LocalFS/Run` does. The dashboard
   uploads it and becomes the control panel.
5. **G-code over WiFi** (ESP32), streamed like a FluidNC sender (send a line, wait for `ok`)
   or uploaded as a file, as the user does with FluidNC today.

Plotter notes kept for that project: about 0.5 A at 5 V for both motors holding in full step
plus the board (estimate, not measured), the motors hold the whole time, and a pen-lift
servo needs one more pin.

## Motion platform plan (agreed 2026-12-15)

The repo became `motion` (was `stepper-driver`) and grows from a controller into a small
CNC platform: one firmware, many machines, one web app. The wall plotter is the first
machine; a laser cutter or other machines may follow. **Status (2026-12-15):** the layout
below exists for `core/`, `boards/`, `host/`, `config/` and `machines/wall-plotter`; `web/`
has the linkage simulator. **Done on the PC:** wall-plotter kinematics and the pen servo
(steps 1 and 2 of the order below): every PC test and the end-to-end test on a simulated ESP32
pass, and the maths agree with the simulator's. On the ESP32, one cord and the pen servo work
(the user's bench test with one 28BYJ-48); two cords at once haven't run yet.

    core/          shared C++ (motion, control, machine). A new board is a new boards/ folder
    boards/pico/   Pico 2 firmware. boards/esp32/: ESP32 firmware. The user may go ESP32-only
    host/          Python: diagnostics, benchmarks, the test harness around sim_board
    config/        example machine configs
    web/lib/       shared JS: paths/ (image and text -> paths), gcode/ (paths -> G-code, tool
                   profiles: pen, laser), kinematics/ (reach and limits), sender/ (streaming)
    web/studio/    the app: load an image, process it, preview it on the machine, send it
    web/sim/       the linkage simulator (five-bar, serial arm, wall plotter)
    machines/X/    a machine is config, not firmware: X.cfg, a web profile, hardware docs

Decisions:
- **A machine is a config.** Kinematics are chosen in the config (`kinematics: wallplotter`,
  with a `[wallplotter]` section: anchors, segment length) and built into `core/` for every
  board, as FluidNC does. No firmware build per machine.
- **Servos in the motion controller**, e.g. the wall plotter's pen lift (Z or M3/M5).
- **Grbl/FluidNC-compatible streaming:** send a line, wait for `ok`; `?` gives status. One
  sender then drives this firmware and FluidNC, and tools such as LightBurn (for a laser)
  work. This decides how step 5 above is built. The same protocol over USB and WebSocket.
- **Web is the product, Python is for diagnostics.** New user-facing features go in `web/`.
  `host/` stays as the bench and test tool; it isn't ported or grown. Connections: WebSocket
  (ESP32 WiFi, any browser) and Web Serial over USB (Chrome; Firefox 151+ on desktop since
  May 2026). Test the web app against `sim_board` through a serial/WebSocket bridge.
- **Reuse from other projects, don't merge them.** EggSpiralbot (`~/Programming/EggSpiralbot`)
  stays as it is, purpose-built and tested on FluidNC; it may move to the web app later. Port
  and improve its image processing and path planning (`plotter.html`: tracing, fills,
  simplify, path ordering, Hershey text) and its sender (`shared/fluidnc-protocol.js`) into
  `web/lib/`, without the egg-specific parts. The servo arm stays in the sketches repo
  (`MicroController/sketches/servo`); its simulator was copied to `web/sim/`.
- Build only what the wall plotter needs, but keep machine-specific code out of `web/lib/`
  and `core/`. The test of reuse is moving the egg-bot onto the web app.

Order (agreed 2026-12-15, refined 2026-12-17):
1. Wall-plotter kinematics in `core/` (**done**; left cord checked on ESP32).
2. Pen servo in `core/` (**done**; checked on ESP32).
3. ~~Grbl-style streaming~~ → **Retired (2026-12-17)** in favor of **Motion Protocol v1** (no external LightBurn/UGS dependency needed).
4. WiFi and WebSocket on the ESP32 (**done**: NVS credentials via `wifi ssid`/`wifi password`, dual-core split with serial/WiFi on core 0 and motion on core 1, TX power capped at 9.5 dBm with 50 min zero-drop soak; see `boards/esp32/README.md`, "WiFi").
5. **Phase 1 — Core firmware gaps & Motion Protocol v1 (done 2026-12-17):**
   - A/B-benchmarked Grbl (A) vs Batched ASCII (B) vs **C1 Binary Cartesian** vs C2 Binary Motor Moves on real ESP32 WiFi (results: `docs/TESTS.md`). C1 tied C2 at ~930 seg/s (+28% over Grbl, 63× fewer RX frames, 9–25× fewer TX frames, 3.2× less CPU) while keeping files 2.1× smaller on straight lines and calibration-independent on the board.
   - Replaced Grbl with unified **Motion Protocol v1** (`core/control/protocol.*`): JSON control/telemetry (`cord` raw per-cord jog, Cartesian `jog`, `hold`/`resume`, `pen up|down|<us>`, `zero`, `cfg`, `wifi`, `perf`, push `telemetry`) + C1 Binary Cartesian streaming (`0x02 'M'` + `seq` + `CRC32` + credit ACKs). Freed ~4.9 KB static DRAM.
   - Upgraded `host/dashboard.py` with WiFi WebSocket (`ws://motion.local/ws`), C1 streaming, Hold/Resume, live XY/cord readout, raw cord jog, Go Home, and live pen µs test.
6. **Phase 2 — `web/lib/sender` + Studio Shell (Calibrate, Preview, Run):**
   - Direct browser connection over WebSocket (`ws://motion.local/ws`) and Web Serial using Motion Protocol v1 (no local bridge server required).
   - **Calibration UI** for physical bring-up: individual cord jog (`cord`) + 1-click direction reverse, spool `rotation_distance` calibration from measured pull, live pen servo µs slider (`pen <us>`) + `move_time` tuning, wall anchor geometry + Zero Home (`zero`) + calibration patterns (cross/square).
   - **Live Wall Preview** reusing `web/lib/kinematics/kinematics.js` (spools, strings, high-tension safe zone, bounding box, dry-run animation, and live gondola tracking from pushed `telemetry_status`) + C1 binary streaming.
7. **Phase 3 — Image / SVG / Text studio (`web/lib/paths/`, `web/lib/gcode/`):**
   - Port and modernize EggSpiralbot's `plotter.html` (tracing, fills, simplify, path ordering) and `hershey.js` stroke text into Studio's Design tab, compiling directly to C1 binary streams (and uploaded C1 flash jobs).
8. **Future machines on this firmware:**
   - **EggSpiralbot migration:** replace FluidNC on the EggSpiralbot ESP32 board (2× A4988 + pen servo — already supported by `core/` via config!) with this Motion Protocol v1 firmware and drive it from the same Web Studio.
   - **Standalone uploaded C1 jobs:** store preprocessed C1 binary files on ESP32 flash (LittleFS) and play them back through the same decoder without a connected browser.
   - **v2 Wall-plotter auto-homing:** crimp/magnet beads on the braided lines + Hall-effect or eyelet microswitches at each spool exit (`L_left` / `L_right` homing).

Proposed, not yet decided: new features ESP32-first; the Pico keeps what it has (it got the
kinematics, not the servo).
Not built yet: cord tension and sag in firmware (the JS simulator models tension), homing, arcs,
and running stored jobs from flash (`$LocalFS/Run`).

Principles (the user, 2026-12-15, updated 2026-12-17): don't rebuild FluidNC. Own the protocol
(`Motion Protocol v1`: JSON control/telemetry + C1 Binary Cartesian frames) and beat FluidNC by
far on the web UI's ease of use and efficiency. **Decided 2026-12-17:**
- **No ASCII G-code parser on the ESP32** (`core/motion/motion_runner.*` takes only C1 binary
  ops, keeping kinematics & calibration on-board; G-code import, simulation and any console run
  in the host/Web Studio, as in Klipper).
- **No Web UI hosted on the ESP32.** Web Studio lives purely on the host (served over plain
  `http://localhost` or LAN HTTP so browsers allow both `ws://motion.local/ws` and Web Serial),
  leaving ESP32 flash and ~52 KB free heap dedicated to motion, WiFi, and future stored C1 jobs.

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
`core/motion/` is plain C++. The step output (PIO and DMA) is the part to replace for each board.
For the ESP32 the plan is D, the Klipper-style method already tested on the Pico:
interval/add/count packets and a timer interrupt per step.

- **Move the D packer into the shared code first.** `next_int` is still in
  `boards/pico/abc/motion.cpp`, not in `core/motion/`.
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

Follow the wiring notes in `boards/pico/README.md`, and keep motor power off when flashing.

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
