# Roadmap

**Done (2026-12-01):** Git, A2 in the motor firmware and dashboard, faster look-ahead, the
dynamic cap, joined moves, two cores for them (an option) and **G-code in the dashboard**. Keep results and summaries short.

## Paused here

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

## Wall plotter: two ULN2003s and WiFi

A hanging wall plotter with two unipolar 28BYJ-48s on ULN2003 boards, run from 5 V and a
battery. A config file can describe it (`config/xy-two-uln2003.cfg`), but **no two-ULN2003
setup has run on a Pico yet**. The G-code and WiFi parts would live in a separate project
that uses this firmware. Ideas so far, none built:
- **Cord lengths.** The motors don't move in X and Y. Each X/Y point becomes two cord
  lengths, after cutting lines into short pieces (about 1 mm), because a straight line
  bends in cord lengths.
- **WiFi, with the plot stored on the board.** Streaming live over WiFi would stall: the Pico
  only queues about 20 ms. Suggested start: the PC parses the G-code and saves the `j ...`
  commands (plus pauses) to a file, an ESP32 (C3, S3 or WROOM) stores it and sends it to the
  Pico over UART as the Pico has room. Later, the Pico could parse G-code itself, as grbl
  and Marlin do, so the ESP32 is only a WiFi file store. That needs a C++ G-code parser.
- **Which chip does the maths.** The planner (`cpp/motion`) uses float and double. The
  RP2350 has a float FPU and a double coprocessor (DCP). The ESP32, S3 and WROOM do float in
  hardware and double in software, and the C3 does both in software.
- **Power.** Estimate, not measured: about 0.5 A at 5 V for both motors holding in full step
  plus the Pico. The motors hold the whole time, because the pen hangs on the cords.
- **Pen lift.** A servo needs one more pin.

## Other boards

Support boards other than the Pico, for example the ESP32, which has no PIO. **Why:** WiFi.
The Picos used here have none. (The Pico 2 W has WiFi and keeps PIO, so it is the other way to
get it.) **For now the project stays on the RP2350 over USB.** An RP2040 board (Pico W) would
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
- **Plan the config file for this.** Add board and step-method fields as well as pins, so
  the ESP32 can reuse the same file.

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
