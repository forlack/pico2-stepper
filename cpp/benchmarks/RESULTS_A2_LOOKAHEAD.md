# A2 and A after the faster look-ahead (2026-12-01)

Pico 2 at 150 MHz, 10 us limit, code in RAM, one axis (X), driver off. **+ means two cores**
(look-ahead on core 0, packing and output on core 1). A2 has a 10 ms packet cap again,
like the motor firmware. Raw data: `quick_lookahead.csv` and `.log`. `--step-wire-unplugged`
was used because the user said all tests could be run. **STEP itself couldn't be checked.**

Top speeds are the Pico's limits, with no spare capacity and pulses far too fast for a real
driver. They're within about 4%, and each passed two 1.5 s runs. **They aren't motor speeds.**

## Top speed

| Test | A | A2 | A+ | A2+ | A2 vs A | A2+ vs A+ |
|---|---:|---:|---:|---:|---:|---:|
| **G-code, 4,096 moves** (moves/s) | 59,679 | 89,194 | 83,404 | **154,060** | 1.49x | 1.85x |
| 80 steps per move (moves/s) | 36,765 | 104,167 | 36,058 | **156,250** | 2.83x | 4.33x |
| 16 steps per move | 69,963 | 139,925 | 97,656 | **213,068** | 2.00x | 2.18x |
| 8 steps per move | 69,963 | 132,979 | 97,656 | **213,068** | 1.90x | 2.18x |
| 1 step per move | 110,051 | 159,405 | 195,822 | **209,205** | 1.45x | 1.07x |
| One long move (steps/s) | 25M | 25M | 25M | 25M | same | same |

- **A2 on one core beats A on two** for G-code and for 80, 16 and 8 steps per move. It
  doesn't for 1 step per move.
- G-code runs the same path faster, with unrealistic acceleration: 205x (A), 306x (A2),
  287x (A+) and 529x (A2+). At normal speed, the file averages only 291 moves/s.
- At 80 steps per move, the runs just above A2+'s top speed failed on delayed steps, not
  underruns. So that limit isn't just CPU.

## CPU load at normal speeds (one run per job, all 32 passed)

Core 0's load with two cores is worked out from look-ahead's planning cost. Core 1 is measured.

| Job | A | A2 | A+ (core 0 / 1) | A2+ (core 0 / 1) |
|---|---:|---:|---:|---:|
| 1 mm lines, 200 mm/s | 0.63% | **0.54%** | 0.09 / 0.56% | 0.09 / 0.47% |
| 0.5 mm lines | 0.91% | **0.68%** | 0.17 / 0.75% | 0.17 / 0.52% |
| 0.2 mm lines | 1.74% | **1.11%** | 0.43 / 1.33% | 0.43 / 0.69% |
| 0.1 mm lines (2,000 moves/s) | 3.10% | **1.82%** | 0.87 / 2.29% | 0.88 / 0.99% |
| 10 mm radius circle | 1.11% | **0.88%** | 0.23 / 0.89% | 0.23 / 0.67% |
| 2 mm radius circle | 1.15% | **0.92%** | 0.23 / 0.93% | 0.23 / 0.70% |
| 1 mm reversals | 1.79% | **1.19%** | 0.02 / 1.79% | 0.02 / 1.19% |
| First 1,000 G-code moves, up to 100 mm/s | **0.47%** | 0.51% | 0.10 / 0.41% | 0.10 / 0.46% |

A still uses less CPU on the first 1,000 G-code moves. Worst error was 10.40 us for A and
10.01 us for A2. Worst jitter was 0.0065 us. **Two cores aren't needed for one motor:** one
core can run 132,979 moves/s of 0.1 mm lines (8 steps), but 200 mm/s only needs 2,000.

## Planning cost (cycles per move, look-ahead included, one core)

"Before" had the old look-ahead and a 3 ms cap (`RESULTS_A2_TWO_CORES.md`).

| Job | Look-ahead: before, now | A2: before, now | A now |
|---|---:|---:|---:|
| 1 mm lines | 1,267, 675 | 3,396, **1,999** | 2,692 |
| 0.1 mm lines | 1,385, 737 | 2,331, **1,648** | 2,340 |
| 10 mm circle | 1,301, 716 | 2,219, **1,504** | 2,110 |
| 1 mm reversals | 2,128, 1,067 | 43,956, **40,891** | 71,435 |
| G-code (4,096 moves) | 1,563, 811 | 3,271, **2,418** | 2,729 |

**Look-ahead changes** (A and D use it too): floats throughout for short moves, fixed-point
position and time, and a backward pass that stops at a speed that hasn't changed. All
5,130,355 values compared had the same step counts and directions. Against an all-double
version, the slow job's worst error fell from 6.07 to 0.11 us, and its worst error between
steps from 0.83 to 0.015 us. On random short moves, the latter rose from 0.018 to 0.065 us.

## Motor firmware: the dynamic cap, run from RAM

- A2 only sends a packet to DMA and PIO when less than 5 ms of motion is left there. Stop
  takes back the packets still in RAM, so packets can last 10 ms again.
- **Stop starts braking after about 8 ms** (longest 13). Normal packing takes 29 ms on the
  default queue.
- **Underrun found and fixed.** After Stop, with a 100 ms queue and a 1 us limit, output ran
  dry in 6 of 224 moves. Refills took up to 1.66 ms but run every 1 ms, so they ran back to
  back and held up the DMA interrupt, which has the same priority. Refills now do DMA's work
  too. That change alone gave 0 of 224, and two later builds also gave 0 of 224. Refills
  also stop planning after 500 us. `hardware_test.py` now includes 60 varied A2 stops.
- **Flash made earlier motor CPU results misleading, so don't compare them with these.**
  Between flash builds, normal packing went from 2,054 to 1,280 cycles per packet without
  its planning code changing. A2 took 7,661 from flash and 4,222 from RAM (6k/s move).
  Running from RAM leaves EN undriven slightly longer at startup. This wasn't measured.
- Rewind records use about 5 KB of RAM, on top of the 1 KB queue.

| Move, from RAM | Normal 2 ms | A2 10 us (10 ms cap) |
|---|---:|---:|
| 6k/s, 8k/s^2 | **0.49%** | 0.50% |
| 50k/s, 100k/s^2 | **0.49%** | 0.86% |
| 150k/s, 2M/s^2 | **0.49%** | 0.55% |
