# Four axes on the Pico: one core, fixed 2+2 or dynamic

2026-12-01, real pulses on GP6-GP13, driver off, 10 us limit, 20 ms queue, running from
RAM. Raw results: `multi_all.*`, `multi_plan_gcode.*` and `multi_speed_gcode.*`.

**Use dynamic for a future multi-axis machine. Keep one core for one motor.** Dynamic was
the fastest in all five jobs, and sharing work cost about 2-2.5% extra planning time. With
normal 3 us pulses, though, one core was enough for the G-code job.

## Top speed (moves/s)

With 0.5 us pulses at least 1 us apart, so pulses aren't the limit:

| Job | One core | Fixed | Dynamic | Dynamic vs fixed |
|---|---|---|---|---|
| All four axes equal | 37,957 | 63,084 | **75,624** | +20% |
| One busy axis (X) | 54,097 | 71,503 | **105,660** | +48% |
| X and Y, some E | 50,468 | 78,857 | **99,957** | +27% |
| X and Z busy (both on core 0 in fixed) | 51,177 | 63,086 | **99,957** | +58% |
| Plotter G-code plus an E axis | 28,848 | 54,632 | **57,991** | +6% |

**With normal pulses (3 us, at least 6 us apart), all three reached the same 19,041 moves/s
on G-code.** Pulses were the limit. One core was 61% busy. Dynamic was also limited by
pulses, at about 82,200 moves/s, in the three uneven jobs. At about 7,600 moves/s of
G-code, CPU use was 29% on one core, 15% + 14% fixed and 15% + 16% dynamic.

In planning-only G-code runs, fixed and dynamic were level: 47,347 and 46,559 moves/s
(one core: 23.6k). Fixed already splits that job 51/49. Those runs used 10x speed, so
don't compare them directly with the top speeds above.

## Checks

- Every pulse was counted. The last 4,096 per axis (or all, if fewer) were within
  1 cycle of the plan and of the other axes. The capture resolution is 2 cycles.
- After each complete run, one core planned the job again. Its packets matched exactly.
- When one axis ran out of steps, all four stopped within 0.76 us (12 tests).
- 90 stops: pulses matched positions on every axis. Braking started after 5.9-15.0 ms.
  Stop's planning took up to 346 us. Its path was only checked on the PC.
- The longest job was 1.3 ms, against 5 ms of motion already sent to the hardware.

## Cautions

- **Top speeds aren't practical limits.** They leave little or no time for USB. Moves
  were loaded first, so USB streaming wasn't tested. Live moves were only tested on the PC.
- All but the G-code job use very short moves (0.2-2.8 microsteps), so many fit in a packet.
- A run fails if over 0.1% of its steps are late because pulses would be too close. An
  earlier version missed this, and three dynamic results (34-55% late) were thrown out.
  G-code top speeds still had up to 0.1% late (586 of 612,328 with normal pulses). The
  others had none.
- No motor or driver was connected to these pins.
