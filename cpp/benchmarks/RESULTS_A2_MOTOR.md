# A2 in the motor firmware (2026-12-01)

Measured on the Pico with the driver off, using `tests/compare_packing.py` (one run
per CPU row, so small differences may be noise). **No motor has run with A2.** This
firmware runs from flash, so don't compare these CPU figures with the RAM results.

## Packets, timing error and CPU

Timing error is worked out on the PC against the ideal ramp. It isn't measured on STEP.
CPU is time inside motion code only, so it leaves out interrupt entry/exit and SDK timer code.

| Move | Packing | Packets | Worst error | CPU | Longest refill |
|---|---|---:|---:|---:|---:|
| 25,600 steps, 6k/s, 8k/s^2 | Normal 2 ms | 2,483 | 10.6 us | 0.78% | 144 us |
| | A2 2 us | 928 | 2 us | 0.65% | 358 us |
| | A2 5 us | 729 | 5 us | 0.52% | 257 us |
| | **A2 10 us** | **627** | **10 us** | **0.43%** | 283 us |
| | A2 25 us | 553 | 25 us | 0.33% | 230 us |
| 100,000 steps, 50k/s, 100k/s^2 | Normal 2 ms | 1,247 | 210 us | 0.78% | 134 us |
| | A2 2 us | 684 | 2 us | 1.48% | 421 us |
| | A2 5 us | 492 | 5 us | 1.04% | 414 us |
| | **A2 10 us** | **396** | **10 us** | **0.78%** | 372 us |
| | A2 25 us | 324 | 25 us | 0.61% | 368 us |
| 300,000 steps, 150k/s, 2M/s^2 | Normal 2 ms | 1,038 | 726 us | 0.78% | 114 us |
| | A2 2 us | 403 | 2 us | 0.69% | 1,405 us |
| | A2 5 us | 330 | 5 us | 0.52% | 665 us |
| | **A2 10 us** | **303** | **10 us** | **0.47%** | 720 us |
| | A2 25 us | 289 | 25 us | 0.46% | 588 us |

The normal error includes any timing offset that builds up over the whole move. It doesn't
mean one step is that far from the next, so it doesn't show how smoothly a motor would run.
A2 also has fewer packets because it allows 10 ms packets, instead of 2 ms.

## Stop delay (20,000 steps/s)

Time from sending `stop` until braking starts, worked out from the finish time. Average
and longest of 8 tries, including USB delay and finding the end of the move (1 ms checks).

| | 5 ms queue | 20 ms queue (default) |
|---|---:|---:|
| Normal 2 ms | 16 ms (longest 19) | 29 ms (longest 34) |
| A2 10 us | 80 ms (longest 90) | 75 ms (longest 88) |
| A2 25 us | 66 ms (longest 87) | 78 ms (longest 87) |

**A2 is slower to stop.** Its packets can last 10 ms, and several are always queued in RAM,
DMA and PIO, so a shorter queue setting doesn't help. Abort isn't affected.

A shorter cap should help, but **its Stop delay and CPU haven't been measured**. Packets
at 10 us, from the PC:

| Move | Normal 2 ms | 10 ms cap (now) | 5 ms | 3 ms | 2 ms |
|---|---:|---:|---:|---:|---:|
| 6k/s, 8k/s^2 | 2,483 | 627 | 1,065 | 1,736 | 2,585 |
| 50k/s, 100k/s^2 | 1,247 | 396 | 576 | 886 | 1,301 |
| 150k/s, 2M/s^2 | 1,038 | 303 | 495 | 754 | 1,075 |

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
