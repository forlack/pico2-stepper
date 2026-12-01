# Roadmap

**Done (2026-12-01):** Git, A2 in the motor firmware and dashboard, the 3 ms packet cap,
two cores in the benchmark, and cheaper A2 packing. Results are in `RESULTS_A2_MOTOR.md`
and `RESULTS_A2_TWO_CORES.md` (in `cpp/benchmarks`). The rest is open unless it says otherwise. Ask the user which to do. Keep results and summaries short.

## PC only: safe to do over SSH

These need no Pico. CPU cycle counts do, so PC tests can show packet counts, timing error, correctness and whether it builds, **but not Pico speed**.

1. **Speed up look-ahead (recommended).** It now appears to limit A2 on two cores, for both
   short moves and G-code (about 1,300-1,560 cycles per move). It would help A as well.
2. **Two-axis A2 on the PC.** One shared clock, wait periods, queued direction changes, and
   a plan to stop both axes if either underruns. Check the step times of both axes.
3. **Use fewer packets at a steady speed.** The 3 ms cap makes A2 cost more than A on 1 mm
   lines and the first 1,000 G-code moves. Find a way to keep Stop fast without it, such as
   long packets that Stop can cut short. Reversals and slow ramps also still need many
   packets. Possible: an optional `add` for A2.
4. **Try pressure advance and input shaping on the PC.** Change the planned motion, then
   compare A2 and D at 5, 10 and 25 us.
5. **Two cores: done in the benchmark, not in the motor firmware.** The motor firmware
   plans one move at a time, so it needs joined moves first (item 6).
6. **Live moves.** Design the USB protocol, buffer limits, and what happens if moves stop
   arriving. Test it with a simulated Pico.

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
