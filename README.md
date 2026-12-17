# Pico 2 stepper: PIO step generation with an error bound

C++ firmware for the Raspberry Pi Pico 2 (RP2350). It drives a step/dir stepper driver
with PIO and DMA, and comes with a desktop dashboard that runs G-code. It started as a
MicroPython experiment. Since then it has grown into a test bed for planning and packing
steps, from one motor up to four simulated axes.

    G-code / moves -> look-ahead -> A2 packer -> packets -> DMA -> PIO -> STEP/DIR

## Features

- **A2 packing.** Each packet is a run of evenly spaced steps, which PIO times to the
  cycle. One packet can cover several moves. Every step is kept within a timing limit
  (10 µs by default) of its ideal time, or within half the gap to the next step, whichever
  is tighter. That means far fewer packets: 627 instead of 2,483 for a 25,600-step move.
- **Joined moves and look-ahead.** Moves flow into each other through corners. Speeds are
  planned across up to 256 moves, so the motor can always stop in time.
- **Stop that takes back unsent packets.** A2 packets can last up to 10 ms. On Stop, the
  Pico takes back anything not yet sent to PIO and brakes along the planned path. Braking
  starts after about 8 ms.
- **G-code dashboard** (Tkinter): G0/G1, G90/G91, G92, G4, Dry run, speed and
  acceleration limits, settings in RPM and RPM/s, and live position and queue status.
- **One or two cores.** Look-ahead can run on core 1. On one motor this barely matters.
- **Four-axis planner** (benchmark only for now). One shared timeline, with wait packets
  for idle axes and Stop braking every axis along the path. A free core takes whichever
  packing job is most urgent. Either core produces exactly the same packets.
- **Checks built into the hardware tests.** A second PIO state machine counts every pulse
  on the STEP pin, and the four-axis benchmark records pulse times.

## Benchmarks

All results are from a Pico 2 at 150 MHz, running from RAM. Full tables are in
[`boards/pico/benchmarks/`](boards/pico/benchmarks).

### One axis: normal batching (A) vs A2, 10 µs limit

**Top speed** (moves/s). These runs used pulses too short for a real driver, so they show
the Pico's planning limit, not motor speed. "+" means look-ahead runs on the second core.

| Job | A | A2 | A+ | A2+ |
|---|---:|---:|---:|---:|
| G-code (4,096 plotter moves) | 59,679 | 89,194 | 83,404 | **154,060** |
| 80 steps per move | 36,765 | 104,167 | 36,058 | **156,250** |
| 8 steps per move | 69,963 | 132,979 | 97,656 | **213,068** |

**CPU at normal speeds:** A2 used less CPU than A in every job except G-code. For example,
0.1 mm lines at 2,000 moves/s took 3.10% with A and 1.82% with A2.

A2 was also compared with a Klipper-style compressor (D). At 2 and 25 µs, D's packet
counts were within about 5% of Klipper's own `stepcompress.c`.

### Four axes: one core vs fixed 2+2 vs dynamic

These runs sent real pulses on GP6–GP13 with the driver off. Dynamic means either core
packs any axis. Top speeds are in moves/s, with 0.5 µs pulses so that the CPU was the limit.

| Job | One core | Fixed 2+2 | Dynamic | Dynamic vs fixed |
|---|---:|---:|---:|---:|
| All four axes equal | 37,957 | 63,084 | **75,624** | +20% |
| One busy axis | 54,097 | 71,503 | **105,660** | +48% |
| X and Y, some E | 50,468 | 78,857 | **99,957** | +27% |
| X and Z (same core in fixed) | 51,177 | 63,086 | **99,957** | +58% |
| Plotter G-code plus E | 28,848 | 54,632 | **57,991** | +6% |

- **Pulse timing:** every pulse was counted. The timed pulses (the last 4,096 per axis)
  were within 1 cycle (7 ns) of the plan and of each other.
- **Stopping:** when one axis ran out of steps, all four stopped within 0.76 µs.
- **Packets:** after each run, one core planned the job again, and its packets matched
  exactly.
- **Normal pulses:** with real-driver pulses (3 µs, at least 6 µs apart), the G-code job hit
  the pulse limit first, at 19,041 moves/s. One core was only 61% busy there.
- **Cost of sharing:** sharing jobs between cores cost about 2–2.5% extra work.

### On a real motor

A bare NEMA-style stepper on (probably) an A4988 ran normal packing, A2, several G-code
jobs, and one or two cores. G-code with A2 reached **72,000 RPM/s acceleration at 1,500 RPM**
without skipping. Very high acceleration could leave mid-band resonance on the unloaded
motor. Lower acceleration didn't.

## Tests

- **PC tests** (`host/test.sh`):
  - **Planner:** checks every step of thousands of moves against exact step times.
  - **Joined moves:** checks the timing of every step, plus Stop.
  - **Four axes:** simulates the planner with every step checked against exact path
    geometry, plus Stop, live moves and one axis running out of steps. It also runs
    two-thread tests, under ThreadSanitizer, AddressSanitizer and UBSan.
- **On the Pico, driver off:** `hardware_test.py`, `joined_test.py`, `gcode_hardware_test.py`
  and `compare_cores.py` run single moves, joined moves, G-code, Stop and Abort, and check
  pulse counts.
- **Benchmarks:** `boards/pico/abc` (one axis: A, A2, B, C, D) and `boards/pico/multi` (four axes) are
  separate firmware. They hold the driver off.

## Build and run

Needs the Pico SDK 2.x and an ARM GCC toolchain.

    host/test.sh                  # PC tests
    boards/pico/build.sh flash    # build and flash the motor firmware
    python3 host/dashboard.py

Wiring (EN = GP2, STEP = GP3, DIR = GP4), microstep switch settings and the full command
list are in [`boards/pico/README.md`](boards/pico/README.md). Design notes are in
[`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md), and lessons learned are in
[`docs/FINDINGS.md`](docs/FINDINGS.md).

## Next steps: multiple axes

1. **Move the four-axis planner into the motor firmware.** Use dynamic cores, stream
   G-code moves live over USB, and cap planning time so USB always gets a turn.
2. **Real multi-axis G-code:** add X, Y, Z and E kinematics to the dashboard and parser,
   with per-axis steps/mm and limits.
3. **Test it on real motors:** two or more drivers, with step timing between axes checked
   on a logic analyzer.
4. **Input shaping and pressure advance:** apply them to the planned motion before packing,
   so A2 and the four-axis planner don't change.
5. **Smaller fixes:** a longer look-ahead for very short moves, removing back-and-forth
   step pairs, and S-curve acceleration to test against resonance.
