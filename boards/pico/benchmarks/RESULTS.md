# PIO benchmark results

Pico 2 (RP2350) at 150 MHz, one motor output, measured 2026-11-30. Motor power was off,
the STEP wire was unplugged and the driver was disabled. One pulse is one step.

## CPU load (core 0, median of 3 runs)

| Test | 0.5 ms batches | 2 ms batches | 20 ms batches |
|---|---|---|---|
| Constant 150k steps/s | 1.78% | 0.59% | 0.24% |
| Constant 1M steps/s | 1.78% | 0.59% | 0.24% |
| Constant 30M steps/s | 1.79% | 0.59% | 0.24% |
| Accelerating toward 20k (1,500 RPM at 1/4) | 1.86% | 0.64% | 0.26% |
| Accelerating toward 80k (1,500 RPM at 1/16) | 1.88% | 0.64% | 0.26% |

- Refill timer on, not moving: 0.13%. It is included in every load above.
- Each extra batch costs about 1,194 CPU cycles in total, mostly planning.
- Load depends on batches per second, not steps per second.
- Idle loop times varied by less than 0.001%. Tests ran without USB commands, other
  interrupts or other work. CPU data came from the build before the start-time fix,
  which did not change how motion runs.

## Batches per second

| Steps per batch | Highest rate that passed 3 runs of 5 s | CPU load |
|---|---|---|
| 1 | 26,251/s | 21.1% |
| 16 | 24,921/s | 20.0% |

- **Use about 25,000/s as the limit, with no safety margin.** Results near 26,250/s were
  mixed: it passed with one step per batch, but 16 steps per batch passed once and
  failed once. Every failure was a reported underrun.
- One step per batch while accelerating to 23,625 steps/s in 1 s passed (one run).
  Accelerating to 26,250 steps/s underran.
- CPU time was not the limit. The likely cause, not yet proven, is that the refill timer
  and DMA interrupts have equal priority. A long refill (up to about 0.25 ms) delays the
  next DMA transfer until the batches already sent to PIO run out.
- The first run of this test was thrown out. Its clock started before the queue was
  filled, so good runs failed the timing check. The firmware now starts it afterwards.

## Above 30M (separate 3-cycle test program)

All 12 runs passed at 30M, 37.5M and 50M steps/s, for both timing and pulse count.
At 50M, that includes 3 runs of 5 s with each pin setting (normal, and fast slew with 12 mA).
The counter reads the real pin but has no spare cycles at 50M, and uses the same clock.
Pulse shape was not measured. These 6.7 ns pulses cannot drive a stepper driver.

## Klipper, for context

[Published RP2350 results](https://www.klipper3d.org/Benchmarks.html): 36 ticks for one
motor (4.17M steps/s at 150 MHz) and 169 ticks for three (2.66M steps/s in total).
That test is constant speed, steps on both edges and plans on a host computer. Its 36
cycles include updating the interval at every step. This is not a like-for-like comparison.

## Raw data

`pio_rate.csv`, `pio_cpu.csv`, `pio_batches.csv`, `pio_fast.csv`. In failed runs, ignore
`batches_per_s`, `cpu_load_pct` and `extra_us`, because the move ended early.
