# A/B/C short-move results

Pico 2 (RP2350) at 150 MHz, 2026-11-30. Motor power off, driver disabled. Separate
firmware in `abc/`. X/Y look-ahead planning, **X output only**, 80 steps/mm,
3,000 mm/s^2, 5 mm/s square corner speed, 3 us pulses, 20 ms queue target, 16 KB
queue. All planning and motion work ran on core 0.

- **A:** evenly spaced PIO batches. Waits before each step so DIR can be queued.
- **B:** interval/add/count, one CPU alarm per step, PIO makes the pulse.
- **C:** the same interval/add/count packets as B. The CPU works out each delay ahead
  of time, then DMA and PIO time the steps.

## Realistic moves

All 96 runs completed with the right number of edges. Timing limit for packing: 2 us.
CPU load is the median of 3 runs.

| Job | A | B | C |
|---|---|---|---|
| 1 mm lines, 200 mm/s (195 moves/s) | **1.24%** | 3.03% | 1.71% |
| 0.5 mm lines (389 moves/s) | **2.10%** | 4.12% | 2.81% |
| 0.2 mm lines (968 moves/s) | **4.73%** | 7.46% | 6.19% |
| 0.1 mm lines (1,926 moves/s) | **9.12%** | 12.94% | 11.74% |
| Circle, 10 mm radius, 0.2 mm lines, 100 mm/s | 3.38% | 3.56% | **3.17%** |
| Circle, 2 mm radius, 0.1 mm lines, 50 mm/s | 3.52% | 3.13% | **2.95%** |
| 1 mm reversals | 3.37% | 2.68% | **2.52%** |
| Real G-code: planning only, whole job | 1.29% | **1.09%** | 1.10% |

25 us is Klipper's own limit (`MAX_STEPCOMPRESS_ERROR` in `klippy/stepper.py`). At 25 us,
whole-job planning for the real G-code was A 1.26%, B 1.06% and C 1.07%.

With a 25 us limit, A's load falls to 2.60% and 2.61% on the circles (C: 3.17% and
2.95%) and 2.42% on reversals (C: 1.29%). Straight lines barely change.

G-code: the first 4,096 X/Y moves of `plotter_output.gcode`, with a median length of
0.051 mm. Pen lifts are skipped and 100 mm/s replaces the file's feed rates. Corners and
acceleration kept it to 291 moves/s on average. The live CPU window covered only about 1 s
of the roughly 14 s job, so that load is **not** a whole-job average. Use the planning row.

## Timing (worst across the realistic jobs, 2 us and 25 us runs)

| | A | B | C |
|---|---|---|---|
| Jitter, highest per-job 99.9% value (median of runs) | 0.006 us | 0.73 us | 0.007 us |
| Jitter, maximum | 0.006 us | 1.90 us | 0.007 us |

Jitter is measured against the **scheduled** step times with the average offset removed,
over at most the first 40,000 edges. A and C are at about the 2-cycle (0.013 us) capture
resolution. Packing error (scheduled vs ideal) is separate and reaches about the chosen
limit. At 2 us it is usually larger than B's jitter. In the speed tests, B's worst jitter
was 2.28 us.

## CPU cost

| Cost | Cycles |
|---|---|
| Look-ahead, per move (the same for all three) | about 3,150-3,450 |
| Packing, per move on straight lines | A 3,300-5,100, B/C 4,900-5,400 |
| C: working out one delay | about 10-15 per step |
| B: inside the step interrupt | about 90-100 per step (not entry and exit) |
| B minus C, total load (80 steps/move, 150k steps/s) | about 123 per step |

Packing varies a lot with the shape of the move. Reversals take over 100,000 cycles per
move at 2 us, because they are slow 80-step moves with many packets.

## Speed limits

2 us limit, very high acceleration, straight moves. Each rate passed 3 runs of 3 s. The
test stopped at 150,000 steps/s. CPU load is in brackets. At "n/a", the CPU was too busy
to measure it, and refills alone used 90-99% of the core.

| Steps per move | A | B | C |
|---|---|---|---|
| 80 | 150k+ (8.8%) | 150k+ (25.6%) | 150k+ (13.3%) |
| 40 | 150k+ (17.1%) | 150k+ (36.1%) | 150k+ (23.6%) |
| 16 | 150k+ (41.5%) | 150k+ (66.9%) | 150k+ (54.8%) |
| 8 | 150k+, 18,750 moves/s (82.7%) | 125k, 15,625 moves/s (n/a) | 140,625, 17,578 moves/s (n/a) |
| 1 | 36,250 moves/s (n/a) | 32,500 moves/s (n/a) | 32,500 moves/s (n/a) |

All 14 failures were underruns. They happened when refills used nearly all the CPU time.
No run failed because B's steps were late. Limits have no safety margin, and the search
only narrows them to within about 4%.

Most queue memory used: A 0.6 KB, B 1.4 KB and C 2.0 KB in the realistic jobs. At 150k
steps/s with 80-step moves, C used 12.2 KB, A 0.7 KB and B 1.6 KB. B filled its 16 KB
queue in the 1-step test.

## Top speeds without the 150k cap (2026-12-01)

Motor power off, STEP unplugged, driver disabled, 2 us timing limit. Pulses were far too
short for a driver. B used a pulse program with no DIR setup time. Packets could hold up
to 65,535 steps, and the half-step-gap error limit was off. A run passed only if every
edge was counted, it ended between 1 ms early and 3 ms late, it reached the target speed
(short lines) and no more than 0.01% of steps were delayed. Each result passed 3 runs of
4 s (one long move) or 3 s (short lines). There is no safety margin.

### One long move

| Version | Top speed | CPU load | Limit |
|---|---|---|---|
| A, 16 KB queue | 25M steps/s (6 cycles) | 1.2% | 5 cycles leaves no time to make up the 4 cycles of packet overhead. 0.007% of steps were delayed at 6 cycles |
| B, 16 KB queue | 1.01M steps/s (148 cycles) | 94.6% | **Refills were starved, see below.** Steps were up to 2.6 us late, over one step apart, so they bunched up |
| C, 16 KB queue | 3.19M steps/s (47 cycles) | 52.5% | 4,096 queued steps do not last between 1 ms refills |
| C, 64 KB queue | 6.0M steps/s (25 cycles) | n/a | Probably CPU time. At 24 cycles, 2 runs passed and 1 underran, with about 95% refill use in that run |

B's fastest tested rate with no step over one step late was 300k steps/s (30% CPU). At
the next rate tested, 500k, the worst step was 2.3 us late and steps are 2 us apart.

**B's 1.01M is a limit of the whole system, not of its step interrupt.** From 150k to 750k
steps/s, a step costs about 150 cycles of total CPU load (about 90 measured inside the
interrupt). Near 1M, the interrupt often handles several steps before it exits, and the
total is about 140. At 146 cycles and below, the next step is always close, so the interrupt
stops exiting. The refill timer then never runs: there were only 17-20 refills before an
underrun after 36-59 ms, instead of about 1,020 in a full run. Steps were still at most
1.06 us late, even at 120 cycles (1.25M steps/s). The step-only limit has not been measured.
Klipper's benchmark queues its moves first, so it doesn't plan on the chip while stepping.

The long-move tests used big packets. At its top speed, A averaged about 43,000 steps per
packet. It was not changing the timing at every step.

### Straight lines made of short moves (16 KB queue)

| Steps per move | A | B | C |
|---|---|---|---|
| 80 | 1.81M steps/s, 22,590 moves/s | 600k, 7,500 (*) | 1.18M, 14,764 |
| 40 | 898k, 22,455 | 416k, 10,388 | 658k, 16,447 |
| 16 | 358k, 22,375 | 224k, 14,013 | 274k, 17,108 |
| 8 | 179k, 22,348 | 126k, 15,783 | 140k, 17,507 |
| 1 | 35k, 35,195 | 32k, 31,820 | 33k, 32,723 |

(*) B's steps were up to 2.0 us late here, more than the 1.7 us between steps.

All 60 failures were underruns. Where load could be measured at these limits, it was about
98%. Step generation also takes more of B's time as the step rate rises. Searches stop
within about 2% of the limit.

### Fixes made along the way

- A's packing could get stuck using one-step packets when behind, and never catch up.
  It now uses a bigger packet. The results above were unaffected (no delayed steps).
- The first 150k-cap runs recorded their end time only after the CPU-load loop, so 20
  heavily loaded runs looked up to 42 ms off. The time is now recorded when motion ends.
  Three repeats of each of the 5 saturated limits (`abc_limits_recheck.csv`) finished
  within 1.4 ms with every edge counted. **The limits above stand.**
- `refill_pct` could wrap and show more than 100%. Ignore those values in
  `abc_single.csv` and `abc_short_limits.csv`. The code is fixed, but these runs came
  before the fix. CPU load is measured separately and is not affected.
- The first 8-step B and C searches started too fast, at 150k. They were rerun from a
  slower speed, and those rows replaced the first ones. The log keeps both.

## What this does not show

- Only X was output. Multi-axis sync, its cost, and stopping every axis after an
  underrun were not tested.
- STEP edges were measured. **DIR was not**, so its setup time is by design only.
- Moves were loaded first. Receiving them live, heavy USB traffic and other
  interrupts were not tested. The capture and the output share the Pico's clock.
- All three planned on the Pico. Packets stop at each acceleration phase, so they cannot
  join across moves. Klipper's can, and its host does the planning. B is our own
  Klipper-style version, **not Klipper**. These are not Klipper's speeds.
- Stopping was not timed. All three target 20 ms of queued motion, and the planner always
  ends its known moves at a stop. "min buffer" is only sampled at the start of a refill.
- A's wait-before-step order and the 3-cycle to 4-cycle packet overhead differ from the
  motor firmware. DMA has a higher priority than refills, but still uses an interrupt
  between blocks of up to 64 words. Automatic DMA switching was not built.
- One motor, with the driver off. This says nothing about how a motor sounds or stalls.

Raw data: `abc_real.csv`, `abc_limits.csv`, `abc_single.csv`, `abc_short_limits.csv`, the
matching `.log` files, and `abc_limits_recheck.csv`.
