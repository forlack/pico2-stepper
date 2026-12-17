# Findings and lessons

## Motor results (by observation)

**2026-12-07, X/Y mode (X: 28BYJ-48 on the ULN2003, Y: bipolar 28BYJ-48 on the A4988):**
the user reported that it works from the dashboard. Before that, a dry run on the Pico
(driver off) ran four moves back to the start with matching step counts and no late
steps, and Stop and Abort both left the axes on the 1:2 diagonal they were moving along.

**2026-12-07, 28BYJ-48 as a bipolar motor on the A4988 (12 V):** after the centre-tap
cut and with the coils paired correctly, it reached 55 RPM, against 25-30 on the ULN2003.
It clicked at the same point each turn until the user turned the gears by hand, then ran
smoothly. With the current limit still at a high (NEMA) setting it got very hot; a lower
limit (about 100 mA) was suggested but not yet tested.

**2026-12-06, 28BYJ-48 on a ULN2003:** 25 RPM worked, and faster attempts failed. The
stepping mode and acceleration for that speed test were unrecorded. In a separate
five-turn full-step move at the original calibration of about 2,038 steps per turn,
the shaft stopped roughly two clock-face minute marks short. The dashboard was set to
2,050 full steps per turn, then 2,048 (an exact 64:1 gearbox, which some batches have;
2,050 isn't a possible tooth ratio, and 2,048 also fits the observation). A slow
many-turn test at 2,048 is still pending.

The old bit-banged MicroPython test used 1,000 µs per half step or 2,000 µs per full
step in its full-step variant. Both delays imply about 14.7 RPM before Python and GPIO
overhead.

**2026-12-01, back at the motor (by feel and sound):**
- **G-code (always A2, 10 us) reached 72,000 RPM/s at 1,500 RPM without skipping.**
  Microstepping wasn't stated (the saved setting was 1/2).
- "Batching" sounded and felt slightly smoother than A2. **It's not yet known
  whether that came from single moves** (where the setting applies) or G-code (where it
  doesn't, so both runs were A2). If single moves: next, compare A2 at 2, 5 and 10 us.
- **50 turns at 1,500 RPM with A2: 72,000 RPM/s left a vibration noise for the whole steady
  part. 12,000 RPM/s sounded smoother.** Steps are the same at steady speed, so this is
  probably mid-band resonance that the sharp start sets off and the bare motor doesn't damp.
  Try a load, a damper, 1/16, nearby speeds, or S-curve acceleration later. Not a firmware bug
  as far as is known. Normal packing at 72,000 hasn't been compared.
- Earlier, a back-and-forth G-code test skipped at 48,000 RPM/s. The settings that differed
  from the 72,000 run weren't reported.

Mounting was not controlled, so **none of these is a reliable baseline**.

| Result | Notes |
|---|---|
| About 18,000 microsteps/s (1,350 RPM, 1/4) | 20 ms batches were probably still on |
| 24,000 (1,800 RPM, 1/4) | 32,000 microsteps/s^2 (2,400 RPM/s) |
| 32,000 (2,400 RPM, 1/4) | Reached with both 0.5 ms and 2 ms batches. Acceleration and distance were not given |
| 1,500 RPM at 1/16 | 80,000 microsteps/s, if it really was at 1/16 |

- **20 ms batches stalled** after a suggested test at 24,000 and 32,000 microsteps/s^2. The
  actual speed wasn't given. 2 and 20 ms sounded the same at lower settings.
- **Mounting matters.** At 32,000 it ran loose on the desk. It also reached "those speeds"
  with its body held in the air, but stalled with the body held down on the table. This
  strongly suggests vibration or resonance, but it hasn't been measured. Next: a proper
  bracket, with and without a rubber damper. Don't hold the motor.
- With the DIP switch backwards, "1/8" was really 1/4, so those runs were asked for twice
  the RPM and acceleration shown. Runs with only switch 2 on and the dashboard at 1/4 had
  the right RPM.
- Estimated furthest distance from the ideal ramp at 32,000 microsteps/s^2 and 1/4 step:
  0.004 full steps for 2 ms batches, and 0.4 for 20 ms (accel x time^2 / 8). At 2,400 RPM,
  a 10 us error is 0.08 full steps. These are calculations, not motor tests.
- The old MicroPython code updated speed every 83 ms, with calculated jumps of about
  240-625 microsteps/s. It could stop from as fast as about 1,340 microsteps/s.

Still needed for a baseline: the mount, supply voltage, current limit, motor model, driver
chip, distance, acceleration and repeat runs.

## Current benchmark results (10 us, from RAM, core 0, X only)

Full tables are in `boards/pico/benchmarks/RESULTS_A2.md`.

- A2 used the least CPU on every quick job except G-code (0.57%, A was 0.52%). Examples for
  A / A2 / D: 0.1 mm lines 3.74 / 2.71 / 5.06%, reversals 3.23 / 2.29 / 2.43%.
- Top speeds for A2: 25M steps/s for one long move (the same as A), 6.5M with 80 steps per
  move, 682k with 8 (85k moves/s), and 95k moves/s with 1.
- A2's planning dropped 44-69%, and look-ahead 45-61%, to about 1,250-1,850 cycles per move.
- On reversals, packing is about 98% of A2's planning time.
- Each job ran once. Top speeds are within about 4%, passed two 1.5 s runs, and have no
  safety margin. They are for straight lines, with pulses too short for a driver.
- With a pre-filled queue, B reached 2.46M steps/s (61 cycles per step) and D 6.52M (23).
  **This is not a fair comparison** with Klipper's published 4.17M (36 ticks at 150 MHz).
  Klipper steps on both edges, flips the pin itself and has its own scheduler.

## ESP32 G-code speed (2026-12-15)

`host/tests/bench_esp32_gcode.py` on the ESP32 (ESP32-D0WD-V3) over Grbl, wall-plotter
config: the spiral (155 short lines) and five 230 mm lines, then `$Perf`. Each stage adds
to the one before. "Queued" is the least motion left in a step ring at a refill: the margin
before an underrun.

| Stage | Spiral parse | Long lines parse | Slowest long line | Least queued | One line: parse only / no-move G1 |
|---|---|---|---|---|---|
| Before: double, 160 MHz, 5 ms rings, 2 mm pieces | 195 ms | 72 ms | 14.5 ms | 0.9 ms | 345 / 573 us |
| 240 MHz | 172 ms | 52 ms | 10.5 ms | 1.0 ms | 298 / 517 us |
| No strtod or printf per line | 77 ms | 44 ms | 8.7 ms | 2.4 ms | 48 / 166 us |
| 100 ms in the step rings | 76 ms | 44 ms | 8.7 ms | 97 ms | same |
| 5 mm pieces | 62 ms | 19 ms | 3.8 ms | 97 ms | same |
| Single precision | 23 ms | 7.4 ms | 1.4 ms | 97 ms | 41 / 64 us |

- Every run ended exactly at 0,0 in the same time (65.3 s, 88.7 s). From the parser stage
  on, every move matched gcode.py's to the bit (`moves_hash`).
- Before, parsing ran in the main loop ahead of the 5 ms step rings: 60 waiting lines (or
  one 230 mm line, 12.5 ms) ran them dry. The stepper stopped, and the runner carried on as
  if the moves were made: the drawing started from the wrong place (the first move lost),
  or stalled. The simulator never showed it (the PC parses in microseconds).
- The C library was the biggest single cost: `strtod` and `snprintf("%g")` (big-number
  arithmetic on software doubles) took about 300 us of a 345 us line. 240 MHz barely
  helped those. Grbl and FluidNC also read numbers with their own code.
- The spiral's slowest line (2.6 ms) is the 2 ms wait while the motors switch on, before
  anything moves; with them on it is 0.84 ms.
- Float: cords are within 0.23 um of double maths and points back within 2.2 um on walls up
  to 2 m (a microstep of cord is 15 um). A float program position drifted 0.1 mm over
  300,000 G91 moves of 0.0001 mm, so positions stay double.
- FluidNC for comparison (source read 2026-12-15): parsing, planning and step preparation
  share core 1 (input and WiFi on core 0), floats, about 12 segments of up to ~10 ms in its
  step buffer, 240 MHz, wall-plotter segments 10 mm.

## Lessons

1. **Run benchmarks from RAM.** When the code moved in flash, the same A build's CPU load
   went from 4.00% (RAM) to 6.66%. B's jitter was 1.07 us from flash and 0.026 us from RAM.
   CPU loads and jitter in `RESULTS_ABC.md` ran from flash. Don't compare them with newer ones.
2. **The right pulse count isn't enough.** Also check the finish time, that the target
   speed was reached, and how many steps were delayed. A run that was too slow once had
   the right count. `quick`, `single` and `short` check these. `check`, `real` and `limits`
   only check the result and the pulse count.
3. Record when motion ends as it happens. The main loop can be held up by tens of ms.
4. Start speed searches slow enough that the first run passes.
5. **B's 1.01M limit was starved refills, not its step interrupt.**
6. Fewer packets don't always mean less CPU. Old A2 had fewer packets than A, but cost more.
7. Top steps/s at constant speed says little about printing. Short moves, joins, curves and
   reversals matter more, and planning is the main cost.
8. The motor firmware's limit of about 25,000 batches/s was underruns at about 20% CPU.
   The likely cause, **not proven**, is equal refill and DMA interrupt priorities. The
   benchmark firmware gives DMA a higher priority, but other things changed too.
9. Pico timing and edge counts share one clock, so they can't show clock error. Pulse shape
   has never been measured, and there's no logic analyzer or scope yet.
10. **Size the half-gap limit from the last step's ideal time, not its scheduled time.** A
    late step otherwise makes the next limit too tight. This caused needless catch-up at
    150k/s in the motor firmware, but it made almost no difference in the benchmark.
11. Long packets delay Stop, because several are always queued. With A2's 10 ms packets, a
    shorter `queue_us` didn't help. A 3 ms cap fixed it but used more CPU. **Taking back unsent packets on Stop worked
    better** (about 8 ms, with 10 ms packets).
12. **Compare A and A2 on the same number of cores.** A gains from two cores as well. On
    G-code, A2 is 1.49x as fast as A on one core, and 1.85x on two (`RESULTS_A2_LOOKAHEAD.md`).
13. On two cores, core 0's measured load is too low for short jobs, because up to 512 spans
    are planned before it's measured. Use look-ahead's planning cost instead.
14. Don't decide from part of a job. A2 plans all 4,096 G-code moves faster than A, but
    uses more CPU on the first 1,000 at normal speed.
15. Check a test's own exit code before committing, not the exit code of a search of its output.
16. **Long refills can hold up the DMA interrupt, because both have the same priority.** With
    A2, this made output run dry after some stops (6 in 224). Making refills do DMA's work
    too fixed it. This supports the likely cause in lesson 8, but doesn't prove it.
17. **The motor firmware's old CPU results from flash weren't reliable either.** It runs
    from RAM now. Don't compare new results with those in `RESULTS_A2_MOTOR.md`.
18. **When Stop takes packets back, always rewind the planner too**, even if the whole job is
    packed. Otherwise the packets that slow down are lost, and the motor stops dead.
19. Use `length / |dx|` for the step length, not `1 / (dx * (1 / length))`. Float rounding
    put reversals up to 10 us off.
20. Test look-ahead accuracy with joined moves and reversals, not just single moves.
21. Check that a test really ran. A Stop test once measured -398 ms because the moves
    never started.
22. **Starting joined moves after a set number of moves can fail**, because tiny moves
    finish before more arrive. Wait for a full queue, the end of the job, or 100 ms.
23. Repeat a comparison before choosing. Two cores seemed better because they hid lesson
    22's problem. It happened on one core in all 20 runs, and not once after the fix.
24. Run Pico tests one at a time, from one script. Separate commands can overlap if they
    move to the background, and their results can't be trusted.

- **Test Stop after one axis has finished.** In the several-axis planner, that could make
  an axis read old moves and add 167 million steps. 1,434 random stops missed it. It was
  found by reading the code, and fixed before it ran on the Pico. Now 810 stops test it.
- **Packets must not depend on when a core learns something.** An axis's end waits did,
  until its end was decided from the path alone.
- **Matching the plan isn't enough, because the plan can have late steps.** Count those too.
- **Check the test's own exit code.** A notification's exit code can come from a later command.
- Rounding in the several-axis planner put steps at most 0.0007 microsteps past the limit, or
  0.0039 while braking (60 seeds). Planned and exact times differed by at most 0.13 us in one
  move. All axes share planned times, so they don't drift apart.

## Klipper

- Its host does look-ahead, pressure advance, input shaping, kinematics and compression. Its
  packets can cover several moves (up to 65,535 steps, one direction), with a 25 us
  early-only limit (`MAX_STEPCOMPRESS_ERROR`).
- At 2 and 25 us with the same limits, D's packet counts were within about 5% of Klipper's
  real code (commit `e6c3e65f`). 10 us hasn't been compared. B, C and D are **not Klipper**.
- Pressure advance and input shaping add small speed changes, so A2 may need more packets
  and D may do better. **Untested.**

## Benchmark result files (moved from AGENTS.md, 2026-12-15)

| File | What's in it |
|---|---|
| `boards/pico/benchmarks/RESULTS_A2_MOTOR.md` | Old motor A2 results. **Its CPU results are unreliable** (ran from flash) |
| `boards/pico/benchmarks/RESULTS_MULTI.md` | **Four axes on the Pico**: one core, fixed or dynamic |
| `boards/pico/benchmarks/RESULTS_CORES.md` | **G-code dashboard, and one core or two** |
| `boards/pico/benchmarks/RESULTS_JOINED.md` | **Joined moves on the Pico**: timing, CPU, Stop, tests |
| `boards/pico/benchmarks/RESULTS_A2_LOOKAHEAD.md` | **Latest A vs A2**, one and two cores, and the dynamic cap |
| `boards/pico/benchmarks/RESULTS_A2_TWO_CORES.md` | Earlier A vs A2 (slower look-ahead, 3 ms cap) |
| `boards/pico/benchmarks/RESULTS_A2.md` | Earlier results with D (10 ms cap, one core) |
| `boards/pico/benchmarks/RESULTS_ABC.md`, `RESULTS.md` | Earlier results. Read the cautions in FINDINGS first |
