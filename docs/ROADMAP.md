# Roadmap

**Done (2026-12-01):** Git, A2 in the motor firmware and dashboard, faster look-ahead, the
dynamic cap, two cores in the benchmark, and **joined moves in the motor firmware on one
core**. Ask the user what to do next. Keep results and summaries short.

## Next: G-code in the dashboard

The user asked for simple G-code, with about **30 mm per turn** and editable limits. This is
the plan they were given. They said the limits must be editable, and agreed to start with
joined moves (done). The dashboard was proposed as the next step after that.

- **The dashboard reads the G-code** and sends `join` and `j` commands in microsteps. It
  works out each move from absolute positions, so rounding doesn't add up.
- Codes: `G0`/`G1 X F` (F in mm/min, stays set), `G90`/`G91`, `G92 X`, `G4 P`. Before any F,
  G0 uses max speed, and G1 needs an F. Y/Z/E moves, arcs and `G28` give an error with the
  line number. Maybe add an "X only" option.
- **Settings to edit and save:** max speed (mm/s, with RPM), max acceleration (mm/s^2) and mm
  per turn (30). Defaults: 450 mm/s (900 RPM) and 600 mm/s^2. Moves over the limits are
  slowed down, and **Check** shows which lines. Changes apply to the next run. The Pico's
  150,000 microsteps/s limit still applies.
- A G-code box, Open file, Check (distance, time, top RPM), Run, and the same Stop and
  Abort. **G-code must never turn the driver on.** It must also work with the driver off.
- For `G4`, wait for the moves before it to finish, then pause.
- Send a command at least once a second during a run, or the Pico stops the motor.
- Include the rewind records in the memory estimate (about 5 KB for A2 single moves, and
  more for joined moves).
- Test with the simulated Pico, then on the real one with the driver off.

**Then: two cores as a setting.** Look-ahead on core 0, and packing, Stop and output on core
1. The span queue is already in place, and Stop doesn't need look-ahead. Compare both on the
Pico, and only make two cores the default if they clearly help.

## PC only: safe to do over SSH

These need no Pico. CPU cycle counts do, so PC tests can show packet counts, timing error, correctness and whether it builds, **but not Pico speed**.

1. **Cheaper A2 for single moves.** It still uses double math for every step time (4,200-6,800
   cycles per packet at 10 us). Joined moves use the faster shared code, so maybe move
   single moves to it too.
2. **Two-axis A2 on the PC (not yet, says the user).** One shared clock, wait periods, queued direction changes, and
   a plan to stop both axes if either underruns. Check the step times of both axes.
3. **Fewer packets on reversals and slow ramps.** Possible: an optional `add` for A2.
4. **Try pressure advance and input shaping on the PC.** Change the planned motion, then
   compare A2 and D at 5, 10 and 25 us.
5. **A longer look-ahead window.** 256 moves isn't enough for very short moves at high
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
