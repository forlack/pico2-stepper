# Roadmap

**Done (2026-12-01):** Git, and A2 in the motor firmware and dashboard. It passed its PC
and driver-off Pico tests. Results are in `cpp/benchmarks/RESULTS_A2_MOTOR.md`. Nothing
below has been started. Ask the user which to do. Keep results and summaries short.

## PC only: safe to do over SSH

These need no Pico. CPU cycle counts do, so PC tests can show packet counts, timing error, correctness and whether it builds, **but not Pico speed**.

1. **Make A2 stop faster (recommended).** Stop takes about 80 ms to start braking, against
   about 30 ms with normal packing. Change the 10 ms packet cap to 3 ms, then check Stop
   delay and CPU on the Pico with `compare_packing.py`. On the PC, 3 ms still makes 27-30%
   fewer packets than normal packing on the three moves in the results.
2. **Two-axis A2 on the PC.** One shared clock, wait periods, queued direction changes, and
   a plan to stop both axes if either underruns. Check the step times of both axes.
3. **Fewer packets on ramps, reversals and G-code.** Use `motion_compare` to check packets
   and error. Confirm the CPU cost on the Pico later. Possible: an optional `add` for A2.
4. **Try pressure advance and input shaping on the PC.** Change the planned motion, then
   compare A2 and D at 5, 10 and 25 us.
5. **Split work between cores.** Design and build a queue between look-ahead (core 0) and
   packing and output (core 1). Test its logic on the PC. Speed needs the Pico.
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
