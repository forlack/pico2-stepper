# Roadmap

**Done (2026-12-01):** Git, A2 in the motor firmware and dashboard, faster look-ahead, the
dynamic cap, joined moves, two cores for them (an option) and **G-code in the dashboard**. Keep results and summaries short.

## Paused here

The user is stopping for now. They ran normal packing, A2, G-code and both core settings on
the motor, and said it all works fine. The detailed comparisons below have not been reported.
Don't start anything below unless they ask.

**Several axes (done as a PC simulation and a Pico benchmark).** Results are in
`RESULTS_MULTI.md`. If they build a multi-axis machine, use **dynamic** cores. Still needed:
put the planner in the motor firmware, stream live moves to it over USB, cap planning time
so USB keeps working, and test more drivers. Smaller jobs than 4 packets may also help.

## PC only: safe to do over SSH

These need no Pico. CPU cycle counts do, so PC tests can show packet counts, timing error, correctness and whether it builds, **but not Pico speed**.

1. **Cheaper A2 for single moves.** It still uses double math for every step time (4,200-6,800
   cycles per packet at 10 us). Joined moves use the faster shared code, so maybe move
   single moves to it too.
2. **Remove back-and-forth step pairs.** Crossing half a microstep and reversing makes two
   opposite steps that can be too close together, so one is late.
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
- Measure USB load and DIR timing.

## Needs the user at the motor

- Identify the driver chip. Check STEP, the switches, and one slow turn.
- Mount the motor properly, then compare the current packing with A2 at 2, 5, 10 and 25 us.
  Use the same mount, speed, acceleration and distance, with several runs each. If 5 us
  costs about the same and runs smoother, use it.
- Compare a solid mount with a rubber damper, and note when any stall happens.
