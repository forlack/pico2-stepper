# A2 compared with A and D at 10 us

Pico 2 at 150 MHz, 2026-12-01. One axis (X) output, core 0 only, 1/16 (80 steps/mm),
3,000 mm/s^2. All code runs from RAM. Motor power off, STEP unplugged, driver disabled.
**10 us is now the standard limit.** A and A2 may be up to 10 us early or late, and D up to
10 us early only, like Klipper. A checks some points in each packet, so it can go slightly
over (10.41 us at most here). Raw data: `quick_a_a2_d_10us.csv` and `.log`.

- **A:** one interval and count per packet. A packet ends with its move or ramp section.
- **A2:** the same packets and PIO program. A packet can continue into later moves.
- **D:** Klipper-style interval/add/count packets. Its packet counts were within about 5%
  of Klipper's real `stepcompress.c` at 2 and 25 us. It steps with a SysTick interrupt.

## CPU load, one run per job (all 24 passed)

| Job | A | A2 | D |
|---|---|---|---|
| 1 mm lines, 200 mm/s | 0.69% | **0.63%** | 3.84% |
| 0.5 mm lines | 1.04% | **0.87%** | 4.01% |
| 0.2 mm lines | 2.09% | **1.58%** | 4.49% |
| 0.1 mm lines | 3.74% | **2.71%** | 5.06% |
| 10 mm radius circle, 100 mm/s | 1.28% | **1.13%** | 2.99% |
| 2 mm radius circle, 50 mm/s | 1.32% | **1.17%** | 2.25% |
| 1 mm reversals | 3.23% | **2.29%** | 2.43% |
| First 1,000 G-code moves, up to 100 mm/s | **0.52%** | 0.57% | 0.79% |

Worst jitter: A and A2 0.006 us, D 0.037 us. Each load covers about 1 s of a job of 1.5 s or more.

## Top speed (two 1.5 s confirming runs, found to within about 4%)

| Steps per move | A | A2 | D |
|---|---|---|---|
| One long move | 25M steps/s | 25M steps/s | 320k steps/s |
| 80 | 2.78M (34,722 moves/s) | **6.52M (81,522)** | 435k (5,435) |
| 16 | 915k (57,165) | **1.32M (82,237)** | 371k (23,205) |
| 8 | 456k (56,991) | **682k (85,227)** | 309k (38,580) |
| 1 | 78.9k moves/s | **95.1k moves/s** | 94.8k moves/s |

Straight lines only, with pulses too short for a driver and no safety margin. The half-gap
limit was off for A and A2 on one long move, but D always uses it. D also plans every step
here, unlike the step-only test below.

## Planning cost at 10 us (cycles per move, look-ahead included)

Short runs of 300 moves (circles and G-code ran all their moves), so straight lines include more ramp.

| Job | A before | A now | A2 before | A2 now | D now |
|---|---|---|---|---|---|
| 0.1 mm lines | 6,098 | 2,900 | 6,620 | **2,499** | 4,330 |
| 10 mm circle | 5,537 | 2,599 | 7,312 | **2,231** | 6,639 |
| 1 mm reversals | 150,823 | 151,536 | 181,283 | **100,886** | 103,177 |
| G-code (4,096 moves) | 6,708 | **3,453** | 10,531 | 3,705 | 4,525 |

Look-ahead went from 2,992-3,356 to 1,253-1,843 cycles per move, for all three versions.
A2 changes: works out directly how far a packet can go at constant speed, uses whole-number
interval math, does not repeat step times, stops chasing small gains, and does not extend a
packet past 10 ms. On the PC, step times differ from the old planner by under 0.35 us, or by
up to 1.5 us over a job of about 110 s (reversals). Step counts and directions are identical.

## Other findings

- **Step output only** (queue filled first, 60,000-step packets): B 2.46M steps/s (61
  cycles), D 6.52M (23 cycles). See `abcd_step_only.csv`. Not a like-for-like comparison
  with Klipper's 36 cycles.
- **Code in flash made earlier results worse.** The same A build went from 6.66% to 4.00%
  CPU from RAM (16-step lines, 2 us). B's worst jitter there went from 1.07 to 0.026 us. So
  CPU loads and jitter in `RESULTS_ABC.md` depend on where the code sat in flash.
- `abcd_real_2us_25us_partial.csv` is an unfinished five-version test from before these
  changes. It has straight lines and circles only.

## Not tested

More than one axis, DIR timing, moves arriving live, USB load, Stop, pressure advance, input
shaping, or A2 on a motor. **A2 is not in the motor firmware yet.**
