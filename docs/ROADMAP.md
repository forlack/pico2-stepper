# Roadmap

**Done (2026-12-01):** Git, A2 in the motor firmware and dashboard, faster look-ahead, the
dynamic cap, joined moves, two cores for them (an option) and **G-code in the dashboard**. Keep results and summaries short.

## Next: several axes (approved by the user)

1. **Two axes on the PC.** One shared timeline, corners, waits, and a Stop that keeps both
   axes on the path. If one axis runs out of steps, both must stop.
2. **Four axes on the Pico, with real pulses.** Compare one core, fixed 2+2 and dynamic, with
   equal and uneven loads. Start with planning only. Then use PIO output on GP6-GP13, start
   all axes together, check every pulse count, and measure timing on and between axes.
   Find the top speed, and check that one axis running out of steps stops all four.

**Dynamic cores (the user's idea).** Move packing work between cores, not whole axes:
- Each axis's DMA interrupt stays on one core. Each axis keeps its own data, and only one
  core can work on it at a time.
- A free core takes the axis with the least motion queued, does a small amount of packing,
  and lets it go. Either core must make the same packets for the same planned motion.
- Stop makes both cores pause first, then every axis brakes from one point. Each job must
  be much shorter than the 5 ms already sent to the hardware.
- One axis can't use both cores at once.
- Use it if it clearly wins with uneven loads and costs little with equal ones. Otherwise,
  use fixed 2+2: X, Z and look-ahead on core 0, Y and E on core 1. Choose by workload.

**First estimate for G-code:** look-ahead takes 811 cycles per move, and packing takes 1,607 per
axis. That gives 20,700 moves/s on one core, 37,300 with fixed 2+2, and 41,400 with perfect
balance. It assumes every axis costs the same as X, and leaves out the other axes' steps,
USB, interrupts and shared memory. One motor still uses one core.

## PC only: safe to do over SSH

These need no Pico. CPU cycle counts do, so PC tests can show packet counts, timing error, correctness and whether it builds, **but not Pico speed**.

1. **Cheaper A2 for single moves.** It still uses double math for every step time (4,200-6,800
   cycles per packet at 10 us). Joined moves use the faster shared code, so maybe move
   single moves to it too.
2. **Two-axis A2 on the PC** (approved, see above). One shared clock, wait periods, queued direction changes, and
   a plan to stop both axes if either underruns. Check the step times of both axes.
3. **Fewer packets on reversals and slow ramps.** Possible: an optional `add` for A2.
4. **Try pressure advance and input shaping on the PC.** Change the planned motion, then
   compare A2 and D at 5, 10 and 25 us.
5. **A longer look-ahead window (recommended for one motor).** 256 moves isn't enough for very short moves at high
   speed (see `RESULTS_JOINED.md`).

## Needs the Pico, with the driver off

This can be done over SSH too, because the Pico is still plugged in. Follow the safety section in `HANDOFF.md`. Answers last for the trip they were given for, unless the user returns or the setup may have changed.

- Force an underrun with A2 in the motor firmware. This hasn't been tested.
- Run `quick` after each A2 change. It needs STEP unplugged. `tools/plan_cost.py` gives
  planning cycles per move, with normal pulses.
- Measure USB load, both cores, two axes, and DIR timing.

## Needs the user at the motor

- Identify the driver chip. Check STEP, the switches, and one slow turn.
- Mount the motor properly, then compare the current packing with A2 at 2, 5, 10 and 25 us.
  Use the same mount, speed, acceleration and distance, with several runs each. If 5 us
  costs about the same and runs smoother, use it.
- Compare a solid mount with a rubber damper, and note when any stall happens.
