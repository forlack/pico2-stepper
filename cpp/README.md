# Pico 2 stepper: batch PIO

New here? Start with `../README.md`.

    planner -> packets -> RAM ring -> DMA -> PIO -> STEP pin

A 1 ms timer keeps the packet queue full. A second PIO state machine counts
the edges on the real STEP pin. All distances are **microsteps**.

## Wiring (motor power OFF)

| Driver | Pico 2 | Physical pin |
|---|---|---|
| G (logic ground) | GND | 38 |
| V (logic supply, 3.3 V) | 3V3 OUT | 36 |
| EN | GP2 | 4 |
| STEP | GP3 | 5 |
| DIR | GP4 | 6 |

- Never connect motor power to V or the Pico. If V is an output on your driver
  board, do not connect it to 3V3 OUT.
- Motor supply ground and logic ground must be connected.
- Add a 10k resistor from EN to 3.3 V. The firmware cannot hold EN high during
  reset or in BOOTSEL, so without it the driver can turn on.
- On a bare A4988 module, connect RESET to SLEEP.
- Never plug in or unplug the motor while the driver is powered.

Pins and pulse timing are in `src/config.hpp`.

### 28BYJ-48 on a ULN2003 board instead

| ULN2003 board | Pico 2 | Physical pin |
|---|---|---|
| IN1 / IN2 / IN3 / IN4 | GP6 / GP7 / GP8 / GP9 | 9 / 10 / 11 / 12 |
| − (GND) | GND | 13 |
| + (5 V) | a separate 5 V supply, not the Pico | |

Choose **28BYJ-48 + ULN2003** under Driver in the dashboard (or send
`driver uln2003 half|full`). The Pico then loads only that driver's PIO program, and none
of the A4988 ones. EN stays high, and STEP and DIR stay low. "Enable driver" powers the
coils, and "Disable" turns them off. The dashboard uses 2,048 full steps or 4,096 half
steps per output turn. Single moves need A2 (the dashboard always uses it).

### 28BYJ-48 as a bipolar motor on the A4988

Cut the PCB trace under the motor's blue cover that joins the red centre tap to both
coils. Red then reads open to every wire, and each coil reads about 100 Ω.

| 28BYJ-48 wire | A4988 |
|---|---|
| Orange / Pink (one coil) | 1A / 1B |
| Yellow / Blue (the other coil) | 2A / 2B |
| Red | not connected |

Pololu-style boards run 2B, 2A, 1A, 1B down the side, and the motor's own connector
order (blue, pink, yellow, orange) splits the coils wrongly: either mistake makes the
motor buzz and click in place. Swap the two wires of one coil to reverse it. Choose
**28BYJ-48 bipolar + A4988** in the dashboard: the Pico gets `driver a4988`, and a turn
is 2,048 full steps times the microstepping. Set the current limit to about 100 mA
(Vref = I × 8 × Rsense, 0.08 V with R100 sense resistors). Above about 120 mA the
driver never limits the current at 12 V, and the motor gets hot.

### Two motors: X/Y mode

X is the 28BYJ-48 on the ULN2003 (GP6-GP9) and Y is on the A4988 (GP2-GP4), wired as
above at the same time. For now that's the only pairing, because each driver has its own
pins. In the dashboard, set **Driver** to 28BYJ-48 + ULN2003, then choose a **Y driver**
and its microstepping. Move then has an axis choice, and G-code takes X and Y.

It has run on the motors and works (2026-12-07).

## Microstep switches

**On this driver board, the DIP switch is fitted backwards.** Follow the board's
silkscreen, not the numbers on the switch: switch 3 = MS1, 2 = MS2, 1 = MS3.
Turn motor power off before changing them, then set the dashboard to match.

A4988 settings (the chip marking hasn't been checked; a DRV8825 differs above 1/8):

| Microstepping | MS1 (switch 3) | MS2 (switch 2) | MS3 (switch 1) |
|---|---|---|---|
| Full step | off | off | off |
| 1/2 | ON | off | off |
| 1/4 | off | ON | off |
| 1/8 | ON | ON | off |
| 1/16 | ON | ON | ON |

After a change, test one slow turn (60 RPM). If it isn't exactly one turn, the
switches and dashboard don't match.

## Build

    ./build.sh          # build
    ./build.sh test     # planner tests on this computer
    ./build.sh flash    # build and flash. Turn motor power off first
    python3 tests/hardware_test.py   # dry run. Turn motor power off first
    python3 tests/joined_test.py     # joined moves, about 4 minutes. Add --cores 2. Same rules
    python3 tests/compare_cores.py   # one core or two, about 4 minutes. Same rules
    python3 tests/gcode_test.py      # the G-code reader. No Pico needed
    python3 tests/gcode_hardware_test.py FILE.gcode   # the real dashboard and Pico. Same rules
    python3 tests/compare_packing.py # CPU and Stop delay, about 3 minutes. Same rules

## Step-rate benchmark

**Turn motor power off and unplug the STEP wire from the Pico first.** Pulses
are far too fast for a driver. The driver stays disabled.

    python3 tests/bench_rate.py --step-wire-unplugged

Results go to `benchmarks/pio_rate.csv`. One pulse is one step.

CPU load, batches per second and the 50M test (same setup, a few minutes each):

    python3 tests/bench_system.py --step-wire-unplugged cpu
    python3 tests/bench_system.py --step-wire-unplugged batches
    python3 tests/bench_system.py --step-wire-unplugged fast

These save `pio_cpu.csv`, `pio_batches.csv` and `pio_fast.csv`. Their benchmark
options only work with `dry on`.

## A/B/C short-move benchmark

`abc/` is **separate firmware** that cannot turn the driver on. Turn motor power off,
then, from `abc/`:

    ./build.sh test     # PC tests
    ./build.sh flash    # replaces the motor firmware
    python3 bench_abc.py quick --gcode FILE.gcode --step-wire-unplugged   # main test, 10 minutes
    python3 bench_abc.py check
    python3 bench_abc.py real --gcode FILE.gcode
    python3 bench_abc.py limits
    python3 bench_abc.py single --step-wire-unplugged
    python3 bench_abc.py short --step-wire-unplugged
    ../build.sh flash   # put the motor firmware back

`single` and `short` send pulses far too fast for a driver, so **unplug the STEP
wire too**.

`quick` tests A and A2 on one core, and A+ and A2+ on two. Use `--modes A,A2,D` to
choose others. With `--gcode`, it also tests how fast the G-code can run. The latest
results are in `benchmarks/RESULTS_A2_LOOKAHEAD.md`. Earlier ones, with D, are in
`benchmarks/RESULTS_A2.md` and `benchmarks/RESULTS_ABC.md`.

## Four-axis benchmark

Separate firmware with the driver always off. **Motor power off, and nothing connected to
GP6-GP13.** The results are in `benchmarks/RESULTS_MULTI.md`.

    ./multi/build.sh flash
    python3 multi/bench_multi.py all                        # about 14 minutes
    python3 multi/bench_multi.py speed --gcode FILE.gcode   # about 4 minutes
    ./build.sh flash && python3 tests/hardware_test.py      # put the motor firmware back

## Control

`batch_us` can be 500 to 100000. Batches over 20000 are for experiments: speed
changes are coarse, moves can end abruptly, and `stop` responds slowly.

**A2 packing** (`set a2 1`, off by default) keeps every step within `limit_us` of its
ideal time (1 to 25, 10 by default), or half a step gap if that's smaller. It ignores
`batch_us`, and packets can last up to 10 ms. Stop starts braking after about 8 ms, because
it takes back packets that have not been sent yet. Normal packing takes about 30 ms. A2 has run on a motor and works. Results are in
`benchmarks/RESULTS_A2_LOOKAHEAD.md`.

**Joined moves** keep their speed from one move to the next, and only stop for reversals,
the end, Stop, or late moves. They always use A2, with the `accel`, `limit_us` and `queue_us`
settings. The `speed`, `start` and `a2` settings aren't used.

    join begin               # or give an acceleration: join begin 50000
    j 400 8000 400 8000      # up to 16 moves: STEPS SPEED. Lines must be under 256 characters
    join end                 # no more moves

Replies include `free_moves`, the space left out of 256. Don't send more moves than that, or
the whole line is refused. Motion starts when the queue is full, 100 ms after the first move, or after
`join end`. `set cores 2` uses both cores, but one is best for one motor (the default).
**Send any command at least once a second, or the motor stops** (`host_timeout`). Single
moves don't have this timeout. G-code (joined moves) has run on a motor and works.

**X/Y mode** (`xy on half|full`, with the driver off) unloads the one-motor PIO programs
and runs both motors along one path. Only joined moves work there:

    join begin 20000 0.5     # ACCEL, then Y_WEIGHT: X microsteps per Y microstep of travel
    j 4096 8192 1365         # up to 8 moves: DX DY SPEED. Lines must be under 256 characters
    join end

Speed and acceleration are along the path, in X microsteps. With Y_WEIGHT set from the
microsteps per mm of each axis, they work out as real mm/s, and corners are right.
`set corner N` is the speed through a 90 degree corner, in the same units. `status`
gives `position` (X) and `position_y`. `xy off` goes back to one motor, on the A4988.

### Dashboard

    python3 dashboard.py               # --scale 1.5 makes it bigger
    python3 tests/dashboard_test.py    # uses a simulated Pico

Only one program can use the port, so exit miniterm first (Ctrl+]). Closing or
disconnecting the dashboard stops the motor and turns the driver off. If the
dashboard crashes or USB is unplugged, a running move can continue.

Speeds are in RPM and acceleration is in RPM/s. The dashboard converts them to
the microsteps/s the Pico uses, so they stay the same when microstepping changes.
The Pico's 150,000 microsteps/s limit is 11,250 RPM at 1/4 and 2,812.5 at 1/16.

Set **Microstepping** to match the driver's switches (it cannot change them).
Turn the driver off to change it. The choice is saved in
`~/.config/stepper-dashboard.json`. After a Pico restart, speeds return to the
firmware defaults, which are in microsteps/s, so check the RPM before moving.

The dashboard estimates each move's batches, time and memory, and shows how full
the queue is. The Pico always reserves 1,024 bytes for the queue (128 batches of
8 bytes) and reuses it, so a longer move doesn't need more.

#### G-code

Type it in or open a file, then click **Check** and **Run**. X is the only axis, unless
a Y driver is set (X/Y mode).

| Code | What it does |
|---|---|
| `G0` / `G1 X.. F..` | Move. F is mm/min and stays set. Before any F, G0 uses max speed, but G1 needs an F |
| `G90` / `G91` | Absolute or relative positions |
| `G92 X0` (or `G10 L20 X0`) | Call the current position X0, for this run only |
| `G4 P500` / `G4 S0.5` | Pause, in milliseconds or seconds |
| `G21`, `M2`, `M30` | Millimetres, and the end of the program |

- **You can change max speed, max acceleration and mm per turn.** They're saved, and apply
  to the next run. Faster moves are slowed down, and Check shows which lines. They don't
  affect single moves.
- Anything else is an error, and nothing runs. **X only** skips other axes, M codes and `$`
  commands, so you can try files for bigger machines.
- Run needs the driver on. **Test run** needs it off, and the motor won't move.
- At 30 mm per turn, `F1000` is 33 RPM and `F45000` is 1,500 RPM. Use 1/16 for short lines.
- **X/Y mode:** X and Y each have a max speed and mm per turn. Each move is slowed so
  neither axis goes over its own, and the acceleration is the lower of the two. Corners
  are taken at up to 5 mm/s.

### Terminal

    python3 -m serial.tools.miniterm --eol LF -e /dev/ttyACM0 115200

(Ctrl+] exits.) Each reply is one line of JSON.

| Command | Effect |
|---|---|
| `enable` / `disable` | Driver on or off. It stays on after a move, to hold position |
| `move N` | Move N microsteps with a ramp. The sign sets the direction |
| `move_const N` | Move at `speed` with no ramp. Can stall the motor |
| `bench PERIOD STEPS` | Speed test, one step every PERIOD clock cycles. Needs `dry on` |
| `join begin` / `j ...` / `join end` | Joined moves (see above) |
| `xy on half\|full` / `xy off` | Two motors (X: ULN2003, Y: A4988), or back to one. Driver off |
| `stop` | Ramp down to a stop, once the queued packets have run |
| `abort` | Stop pulses now. Position becomes uncertain; the driver stays on |
| `set NAME VALUE` | `speed`, `accel`, `start`, `batch_us`, `queue_us`, `a2`, `limit_us`. Applies to the next move |
| `params`, `status`, `zero`, `help` | Show settings or state, zero the position, list commands |
| `dry on` / `dry off` | Send pulses with the driver kept off |
| `bootsel` | Turn the driver off and reboot for flashing |

`position`
counts pulses, so it cannot detect a stalled motor.
