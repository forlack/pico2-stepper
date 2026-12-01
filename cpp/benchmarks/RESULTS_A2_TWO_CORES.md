# A2 and A on one and two cores (2026-12-01)

Pico 2 at 150 MHz, 10 us limit, code in RAM, one axis (X), driver off. **+ means two
cores:** look-ahead on core 0, and packing, refills and the DMA interrupt on core 1.
The benchmark's A2 now has the motor firmware's 3 ms packet cap. A has no time cap,
which slightly favors A. Raw data: `quick_a_a2_two_cores.csv` and `.log`.

Top speeds use pulses far too fast for a real driver, so they aren't motor speeds. They
were found to within about 4% and passed two 1.5 s runs, with no spare capacity.
The user said all tests could be run with the motor disconnected. `--step-wire-unplugged`
was passed on that basis. **The STEP wire itself couldn't be checked.**

## Top speed

| Test | A | A2 | A+ | **A2+** | A2 vs A | A2+ vs A+ |
|---|---:|---:|---:|---:|---:|---:|
| One long move (steps/s) | 25M | 25M | 25M | 25M | same | same |
| 80 steps per move (moves/s) | 35,377 | 85,227 | 35,377 | **104,167** | 2.41x | 2.94x |
| 16 steps per move | 54,506 | 86,806 | 95,663 | **111,607** | 1.59x | 1.17x |
| 8 steps per move | 55,473 | 91,019 | 95,663 | **111,607** | 1.64x | 1.17x |
| 1 step per move | 76,142 | 97,593 | 111,111 | 111,111 | 1.28x | same |
| **G-code (4,096 moves)** | 45,153 | 59,679 | 81,110 | **90,683** | **1.32x** | **1.12x** |

- **G-code:** the same path, run faster. Speeds are multiplied by N and acceleration by N
  squared, which is 155x (A), 205x (A2), 279x (A+) and 312x (A2+). These accelerations
  aren't realistic, so this only tests the Pico.
- **One long move** runs at 6 cycles per step, with CPU load under 1%. At 5 cycles, A and
  A+ failed with 780,739 delayed steps, so the CPU isn't the limit. The test doesn't try
  5 cycles for A2.
- **80 steps per move isn't just a CPU limit for A and A+.** A+ failed at faster speeds with
  delayed steps or underruns, though its cores were about 31% and 63% busy at its top speed.
- **Look-ahead appears to limit A2+** on short moves and G-code. At 8 and 16 steps per
  move, core 1 was 33-38% busy, and the 1,344 cycles per move is close to look-ahead's
  roughly 1,306. In the G-code test, core 1 was 60% busy.

## CPU load at normal speeds (one run per job, all 32 passed)

Core 0's load with two cores is worked out from look-ahead's planning cost. A direct
measurement reads low, because up to 512 spans are planned before it starts. Core 1 is measured.

| Job | A | A2 | A+ (core 0 / 1) | A2+ (core 0 / 1) |
|---|---:|---:|---:|---:|
| 1 mm lines, 200 mm/s | **0.71%** | 0.76% | 0.16 / 0.57% | 0.16 / 0.61% |
| 0.5 mm lines | 1.06% | **0.98%** | 0.33 / 0.75% | 0.33 / 0.67% |
| 0.2 mm lines | 2.14% | **1.66%** | 0.82 / 1.34% | 0.82 / 0.85% |
| 0.1 mm lines | 3.83% | **2.73%** | 1.64 / 2.31% | 1.64 / 1.15% |
| 10 mm radius circle | 1.31% | **1.14%** | 0.43 / 0.90% | 0.43 / 0.73% |
| 2 mm radius circle | 1.35% | **1.15%** | 0.43 / 0.94% | 0.43 / 0.74% |
| 1 mm reversals | 1.82% | **1.25%** | 0.04 / 1.80% | 0.04 / 1.22% |
| First 1,000 G-code moves, up to 100 mm/s | **0.51%** | 0.73% | 0.17 / 0.41% | 0.17 / 0.63% |

**A still wins on 1 mm lines and on the first 1,000 G-code moves.** With a 10 ms cap, before
the whole-cycle change, A2 used 0.64% and 0.57% on them. The cap adds packets: 360 per
second instead of 146, and 384 instead of 268. Worst error was 10.41 us for A and 10.02 us
for A2. Worst jitter was 0.0063 us.

## Planning cost (cycles per move, look-ahead included, one core)

| Job | A2 before | A2 now | A now |
|---|---:|---:|---:|
| 1 mm lines | 3,432 | 3,396 | **3,270** |
| 0.1 mm lines | 2,529 | **2,331** | 2,972 |
| 10 mm circle | 2,296 | **2,219** | 2,678 |
| 1 mm reversals | 106,346 | **43,956** | 73,110 |
| G-code (all 4,096 moves) | 3,907 | **3,271** | 3,482 |

"Before" had the 10 ms cap. It was measured after the two-core change, which cost A2 about
5% more on reversals and G-code than in `RESULTS_A2.md`. **A2 plans all 4,096 G-code
moves faster than A, but not the first 1,000** (packing: 1,791 cycles per move vs 1,056).

## What changed

1. **Two cores.** Spans pass through a 512-entry lock-free queue. A2 packets take at most
   128 new spans, and core 1 only packs once enough are ready, so they never depend on
   timing. In a two-thread PC test with random delays, all 1,057,665 packets matched the
   one-core ones. ThreadSanitizer found no races in the final code.
2. **Skips pieces that can't fit.** If the next step can't join, A2 doesn't try more steps.
3. **Float step times for longer ramps** (up to 100 ms and 1,024 microsteps, was 10 ms and
   256). This helps A and D too.
4. **Whole-cycle times in A2's packing,** instead of doubles. A didn't get this change.
5. **More accurate planning for longer moves.** A new test found steps up to 1.04 us off,
   an error that was there before. Moves over 256 microsteps are now planned in doubles
   (was 2,000). The worst error in that test is now 0.157 us.

## Not tested

More than one axis, DIR timing, live moves, USB load on two cores, Stop in the benchmark,
pressure advance, input shaping, or a motor. **Two cores aren't in the motor firmware.**
