# Roadmap

Nothing here has been started. Ask the user which to do. Keep results and summaries short.

## PC only: safe to do over SSH

These need no Pico. CPU cycle counts do, so PC tests can show packet counts, timing error, correctness and whether it builds, **but not Pico speed**.

1. **Prepare A2 for the motor firmware (recommended).** Build and test it, but don't flash:
   - Keep the current packing as the default, so the two can be compared.
   - Add a timing limit setting (2, 5, 10 or 25 us, 10 by default) to the firmware and
     dashboard, and keep the 10 ms packet cap.
   - Handle the differences: the motor PIO waits after each step and adds 3 cycles per
     packet, and A2 was written for wait-before and 4 cycles. Decide which to use, then
     check the first step, the last step and DIR setup time.
   - Plan Stop carefully. It can only change steps that aren't packed yet, and 10 ms packets
     in PIO's hardware queue could delay it. Keep Abort, underrun checks and edge counts.
   - Stay within the 3 us pulses and 150,000 microsteps/s limit. Add planner tests, and
     hardware tests to run later.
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
7. Start a Git repository (ask first). Leave out `build/`, `build-test/` and `__pycache__/`,
   and ask whether to include `backups/`.

## Needs the Pico, with the driver off

This can be done over SSH too, because the Pico is still plugged in. Follow the safety section in `HANDOFF.md`. Get a fresh confirmation before each session.

- Flash and dry-run the A2 motor firmware, including Stop, Abort and underruns.
- Run `quick` after each A2 change. It needs STEP unplugged. `tools/plan_cost.py` gives
  planning cycles per move, with normal pulses.
- Measure Stop delay, USB load, both cores, two axes, and DIR timing.

## Needs the user at the motor

- Identify the driver chip. Check STEP, the switches, and one slow turn.
- Mount the motor properly, then compare the current packing with A2 at 2, 5, 10 and 25 us.
  Use the same mount, speed, acceleration and distance, with several runs each. If 5 us
  costs about the same and runs smoother, use it.
- Compare a solid mount with a rubber damper, and note when any stall happens.
