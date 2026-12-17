# A2 in the motor firmware (2026-12-01)

**Out of date:** this is from before the dynamic cap, and ran from flash, so its CPU
results are unreliable. See `RESULTS_A2_LOOKAHEAD.md`.

Measured on the Pico with the driver off, using `tests/compare_packing.py` (one run
per CPU row, so small differences may be noise). **No motor has run with A2.** This
firmware runs from flash, so don't compare these CPU figures with the RAM results.

## Packets, timing error and CPU (3 ms packet cap)

Timing error is worked out on the PC against the ideal ramp. It isn't measured on STEP.
CPU is time inside motion code only, so it leaves out interrupt entry/exit and SDK timer code.

| Move | Packing | Packets | Worst error | CPU | Longest refill |
|---|---|---:|---:|---:|---:|
| 25,600 steps, 6k/s, 8k/s^2 | Normal 2 ms | 2,483 | 10.6 us | 0.76% | 138 us |
| | **A2 10 us** | 1,736 | 10 us | 0.72% | 283 us |
| 100,000 steps, 50k/s, 100k/s^2 | Normal 2 ms | 1,247 | 210 us | **0.76%** | 120 us |
| | **A2 10 us** | 886 | 10 us | 1.05% | 302 us |
| 300,000 steps, 150k/s, 2M/s^2 | Normal 2 ms | 1,038 | 726 us | 0.77% | 104 us |
| | **A2 10 us** | 754 | 10 us | 0.70% | 465 us |

The normal error includes any timing offset that builds up over the whole move, so it
doesn't show how smoothly a motor would run. At 50k/s, A2 used 1.55%, 1.16% and 1.00% CPU
at 2, 5 and 25 us. Skipping pieces that can't fit made no real difference to motor CPU.

## Stop delay (20,000 steps/s)

Time from sending `stop` until braking starts, worked out from the finish time. Average
and longest of 8 tries, including USB delay and finding the end of the move (1 ms checks).

| | 5 ms queue | 20 ms queue (default) |
|---|---:|---:|
| Normal 2 ms | 15 ms (longest 19) | 29 ms (longest 34) |
| **A2 10 us, 3 ms cap (now)** | 22 ms (longest 25) | **29 ms (longest 35)** |
| A2 10 us, 10 ms cap (before) | 80 ms (longest 90) | 75 ms (longest 88) |

**The cap fixed the slow Stop.** It costs CPU: with a 10 ms cap, A2 used 0.43%, 0.78% and
0.47% on these three moves, with 627, 396 and 303 packets.

## Checks

- PC: 13,503 A2 cases rebuild every step time and compare it with separately calculated
  ideal times, including after Stop. Every step was within its limit, and none were late.
- Pico, driver off: `hardware_test.py` passed for both packings. It covers edge counts, finish
  times, switching between packings, Stop under USB load and 20 aborts for each packing.
- **Not tested:** forced underruns with A2, pulse shape, real step times, DIR timing, or a motor.

## Differences from the benchmark's A2

1. **The half-gap limit uses the last step's ideal time, not its scheduled time.** The old way
   made the limit too tight after a late step. At 150k/s this caused 4 unneeded catch-up
   steps in a 25,600-step test. In a scratch copy of the benchmark, the same change only
   changed 1 of 24 job and limit results (lines16 at 25 us: 348 packets to 346). G-code
   wasn't included. The benchmark wasn't changed, so its earlier results still apply.
2. Output starts 6 us before the ideal motion. Otherwise the first step of a fast
   constant-speed move would come sooner than the shortest period allows.
3. Each packet adds 3 cycles, not 4, because DIR isn't in the packet.
4. A period can be slightly shorter than the speed setting allows, to correct timing. The
   fastest in the PC tests was 153,061 steps/s. The 6 us minimum period always applies.
