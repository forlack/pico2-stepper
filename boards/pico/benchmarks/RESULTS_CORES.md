# G-code dashboard, and one core or two for one motor (2026-12-01)

Motor firmware, code in RAM, driver off. **No motor has run with this.** Full output:
`compare_cores.log`. To run it again: `python3 tests/compare_cores.py` (about 4 minutes).

**Use one core for one motor (the default).** Two cores work, but hardly change its speed
or Stop. They do make refills shorter, which may matter more with several axes.

| | One core | Two cores |
|---|---:|---:|
| Fastest live rate, 4-step moves (average of 10 runs) | 10,642 moves/s | 11,024 moves/s |
| CPU at about 9,870 moves/s (core 0 / core 1) | 10.6% / 0% | 6.9% / 2.9% |
| Longest refill at about 6,170 moves/s | 663 us | 179 us |
| Longest refill, 4-step moves | 708 us | 295 us |
| Stop starts braking, 20 ms queue (average, longest of 10) | 8.1, 12.6 ms | 8.7, 12.4 ms |
| Stop starts braking, 100 ms queue | 9.4, 13.5 ms | 8.6, 12.7 ms |

- CPU is time inside motion code. It leaves out USB, waiting for the lock, and interrupt
  entry and exit. CPU and refill figures are from one run each.
- **CPU isn't the live limit.** 4-step moves reached about 44% of the requested rate at 16%
  CPU. 256 moves is too short for braking at that speed. USB and the test script may also
  limit it. They haven't been separated.

## Starting too soon (fixed)

Motion used to start once 32 moves were waiting. 32 tiny moves last under 20 ms, so the
motor could start, stop and start again. On one core, two heavy jobs did this in all 20
runs. On two, they never did in that test, **so two cores seemed better than they were.**
Now it starts when the queue is full, after `join end`, or 100 ms after the first move. It
then didn't happen in 60 runs, or in 80 more in the final test (both on one and two cores).

## Two cores

- Core 0 does USB, commands and look-ahead. Core 1 does packing, refills and the DMA
  interrupt. Only joined moves use it (`set cores 2`).
- Both cores share a lock, but look-ahead runs without it. Anything that changes
  look-ahead's data pauses it first. 600 runs on two threads passed, and ThreadSanitizer
  found no races. They had 157 stops and 146 sudden cancels.
- `joined_test.py` passed on one and two cores: 120 stops, 40 aborts and 2 disconnects each.

## G-code dashboard

- The real dashboard ran 9 jobs on the real Pico on each setting, using **Test run** (driver
  off). Every pulse count was right, and each time was within 0.01 s of its estimate. Jobs
  included 300 mm in 1 mm, 0.5 mm and 0.1 mm lines, 0.1 mm lines at 200 mm/s, a 1,500 RPM
  move, and the plotter file (X only). Stop, Abort and closing during a run also passed.
- A test run puts the Pico's position count back when it ends, because the motor didn't move.
- Run asks the Pico for its position first, because the one shown can be out of date.
- **The dashboard has since been used, but how well it fits wasn't recorded.** It wasn't checked by eye for these results. It needs 1,492 x 1,380 px here, where a line of text
  is 28 px. It was 827 x 1,352. Screenshots were black, probably with no monitor on.
- Killing a test during a joined run made the Pico end the run by itself (`host_timeout`).
