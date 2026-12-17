# Pico 2 stepper: batch PIO

New here? Start with `../../README.md`. Paths here are from `boards/pico/`; the dashboard and
the Python tests are in `../../host/`, the config files in `../../config/`.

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

These are the default pins, which a Pico with no saved config uses. A config file can move
them (see "Machine config files" below). Pulse timing is in `src/config.hpp`.

### 28BYJ-48 on a ULN2003 board instead

| ULN2003 board | Pico 2 | Physical pin |
|---|---|---|
| IN1 / IN2 / IN3 / IN4 | GP6 / GP7 / GP8 / GP9 | 9 / 10 / 11 / 12 |
| − (GND) | GND | 13 |
| + (5 V) | a separate 5 V supply, not the Pico | |

Choose the machine config **byj-uln2003.cfg** in the dashboard (or send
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
**byj-bipolar-a4988.cfg** in the dashboard: to the Pico it is an A4988, and a turn is
2,048 full steps times the microstepping. Set the current limit to about 100 mA
(Vref = I × 8 × Rsense, 0.08 V with R100 sense resistors). Above about 120 mA the
driver never limits the current at 12 V, and the motor gets hot.

### Two motors: X/Y mode

A config file with a `[stepper_y]` section turns on X/Y mode. Move then has an axis
choice, and G-code takes X and Y. Each axis can be an A4988 or a ULN2003, on any free pins.
**xy-byj.cfg** (X on the ULN2003 at GP6-GP9, Y on the A4988 at GP2-GP4) has run on the
motors and works (2026-12-07). **Other pairings, such as xy-two-uln2003.cfg, haven't run on
a Pico yet**; only the PC tests and a simulated Pico have checked them.

## Machine config files

Like Klipper's `printer.cfg`, a config file says which driver each axis uses and which
pins it's on. **The Pico keeps its config in flash** and uses it from the moment it starts,
so a reset never brings it up on the wrong pins.

- The dashboard reads the Pico's config when it connects. **Edit config…** opens it in a
  small editor: start from an example in `config/` or a file, then **Check**, **Save to
  Pico** (saved, and in use at once, no reset needed), **Use without saving** (until the
  next reset) or **Revert**. Saving needs the motor stopped and the driver off.
- A Pico with nothing saved, or older firmware, gets the dashboard's last config with
  `axes` on connect, as before.
- `python3 dashboard.py --config FILE` uses a file instead of the Pico's saved config,
  without saving it.
- Flashing new firmware keeps the saved config: it's in the last 4 KB sector of flash,
  which the firmware never uses. `cfg clear` erases it.

    [printer]
    kinematics: cartesian          # or wallplotter, with a [wallplotter] section
    max_velocity: 10               # mm/s along the path (required)
    max_accel: 20                  # mm/s² along the path (required)
    square_corner_velocity: 5      # mm/s through a 90 degree corner (Klipper's default)

    [stepper_x]
    driver: uln2003
    # IN1-IN4: four pins in a row. Listed the other way round, the motor is reversed.
    pins: gpio6, gpio7, gpio8, gpio9
    stepping: half                 # half or full
    full_steps_per_rotation: 2048  # the default for a ULN2003
    rotation_distance: 30          # mm moved per turn of the shaft (required)

    [stepper_y]
    driver: a4988
    step_pin: gpio3
    dir_pin: gpio4                 # !gpio4 reverses the motor
    enable_pin: !gpio2             # optional. ! means on when low, as the A4988 needs
    microsteps: 8                  # must match the MS1-MS3 switches
    full_steps_per_rotation: 2048  # the default for an A4988 is 200
    rotation_distance: 30
    max_velocity: 5                # optional: this axis's own limits, never over [printer]'s
    max_accel: 10

- `kinematics: wallplotter` (two cords hanging a pen, `[wallplotter]` with `left_anchor`,
  `right_anchor` and `segment_length`) runs on both boards. `[pen]` (a servo that lifts the
  pen) is ESP32-only for now: the Pico refuses a config with it. See
  `../../machines/wall-plotter/README.md`; the words are `wall LX LY RX RY SEG` and
  `pen PIN UP_US DOWN_US WAIT_MS` after `max`.
- Pins can be written `gpio6` or `GP6`. GPIO 23-25 and 29 are used on the Pico 2 board,
  so the choices are 0-22 and 26-28.
- A pin can be used only once, except that two A4988s can share one `enable_pin`.
- Unknown sections or options are errors, and so is a missing `microsteps` for an A4988.
- The dashboard sends the whole machine as one command, for example
  `axes x uln2003 6 half y a4988 3 4 !2`. The Pico checks the pins again. An A4988 is
  `a4988 STEP DIR EN`, with EN as `!N`, `N` or `-` (none); a ULN2003 is `uln2003 IN1
  half|full`. `rev` after an axis reverses it: the Pico flips that axis's moves and
  positions, so commands and replies keep the machine's directions.
- Pins a new config doesn't use stay as they were: EN off, and STEP, DIR and coils low.
- Units are mm, as in Klipper. The G-code panel shows these limits; change them with Edit
  config…. G-code moves are capped so no axis goes over its own `max_velocity` and the path
  stays under `[printer]`'s. Acceleration is one value along the path: the smallest of
  `[printer]`'s and each axis's. The Move panel (jogging one motor) still uses RPM, and is
  clamped to the config's limits as G-code is: the log says when, and which option sets it.
- The board enforces them too: `move` and `j` are capped at the saved config's limits,
  whoever sends them. G-code is capped by its parser.
- On the Pico a config can be up to 3,800 bytes, with lines of up to 240 characters.
  Check reports anything longer.
- The Pico stores the text exactly, comments included, along with the `axes` words the
  dashboard made from it (`src/saved_config.*`). It checks the words again when it starts,
  and a damaged record (CRC-32) is ignored.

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
    ../../host/test.sh  # planner tests on this computer
    ./build.sh flash    # build and flash. Turn motor power off first

The test scripts run from `../../host/`:

    python3 tests/hardware_test.py   # dry run. Turn motor power off first
    python3 tests/joined_test.py     # joined moves, about 4 minutes. Add --cores 2. Same rules
    python3 tests/compare_cores.py   # one core or two, about 4 minutes. Same rules
    python3 tests/gcode_test.py      # the G-code reader. No Pico needed
    python3 tests/gcode_hardware_test.py FILE.gcode   # the real dashboard and Pico. Same rules
    python3 tests/compare_packing.py # CPU and Stop delay, about 3 minutes. Same rules

## Step-rate benchmark

**Turn motor power off and unplug the STEP wire from the Pico first.** Pulses
are far too fast for a driver. The driver stays disabled. From `../../host/`:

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
    ./build.sh flash && python3 ../../host/tests/hardware_test.py   # put the motor firmware back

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

**X/Y mode** (`axes x ... y ...`, with the driver off) unloads the one-motor PIO programs
and runs both motors along one path. X runs on pio0 and Y on pio1, started on the same
clock cycle. Only joined moves work there:

    join begin 20000 0.5     # ACCEL, then Y_WEIGHT: X microsteps per Y microstep of travel
    j 4096 8192 1365         # up to 8 moves: DX DY SPEED. Lines must be under 256 characters
    join end

Speed and acceleration are along the path, in X microsteps. With Y_WEIGHT set from the
microsteps per mm of each axis, they work out as real mm/s, and corners are right.
`set corner N` is the speed through a 90 degree corner, in the same units. `status`
gives `position` (X) and `position_y`. `axes` with only an X driver goes back to one motor.

### Dashboard

From `../../host/`:

    python3 dashboard.py               # --scale 1.5 makes it bigger, --config FILE skips the board's config
    python3 tests/dashboard_test.py    # uses a simulated Pico, with the window hidden
    python3 tests/sim_test.py          # end to end, on a simulated ESP32 (./test.sh builds it)
    python3 tests/config_test.py       # config files

`dashboard_test.py` needs a display. On
2026-12-01 it worked over SSH using the desktop's `DISPLAY=:0`, but its screenshot didn't.

It works with the Pico or the ESP32 firmware (`../esp32`): both speak the same commands. It
finds a Pico or an ESP32 dev board's USB serial port by itself; with several, give
`--port`.

Only one program can use the port, so exit miniterm first (Ctrl+]). Closing or
disconnecting the dashboard stops the motor and turns the driver off. If the
dashboard crashes or USB is unplugged, a running move can continue.

Speeds are in RPM and acceleration is in RPM/s. The dashboard converts them to
the microsteps/s the Pico uses, so they stay the same when microstepping changes.
The Pico's 150,000 microsteps/s limit is 11,250 RPM at 1/4 and 2,812.5 at 1/16.

The config file's `microsteps` must match the driver's switches (software can't change
them). Turn the driver off to choose another file. The choice is saved in
`~/.config/stepper-dashboard.json`. After a Pico restart, speeds return to the
firmware defaults, which are in microsteps/s, so check the RPM before moving.

The dashboard estimates each move's batches, time and memory, and shows how full
the queue is. The Pico always reserves 1,024 bytes for the queue (128 batches of
8 bytes) and reuses it, so a longer move doesn't need more.

#### G-code

Type it in or open a file, then click **Check** and **Run**. X is the only axis, unless
the config file has a Y stepper (X/Y mode).

**The board parses the G-code itself** when its firmware reports its board in `params`
(the current Pico and ESP32 firmware). The dashboard sends each line with `g LINE`, a few
ahead, as a Grbl sender does with "ok", and the board plans the moves. Check still shows
the result first, worked out on the PC by `gcode.py`, which matches the board's parser
(`tests/gcode_cross_test.py`). With older Pico firmware the PC parses it and sends the
moves, as before.

| Code | What it does |
|---|---|
| `G0` / `G1 X.. F..` | Move. F is mm/min and stays set. Before any F, G0 uses max speed, but G1 needs an F |
| `G90` / `G91` | Absolute or relative positions |
| `G92 X0` (or `G10 L20 X0`) | Call the current position X0, for this run only |
| `G4 P500` / `G4 S0.5` | Pause, in milliseconds or seconds |
| `G21`, `M2`, `M30` | Millimetres, and the end of the program |

- **Max speed, max acceleration and mm per turn come from the machine config** (`[printer]`
  and each stepper; see "Machine config files"). Faster moves are slowed down, and Check
  shows which lines. They don't affect single moves.
- Anything else is an error, and nothing runs. **X only** skips other axes, M codes and `$`
  commands, so you can try files for bigger machines.
- Run needs the driver on. **Test run** needs it off, and the motor won't move.
- At 30 mm per turn, `F1000` is 33 RPM and `F45000` is 1,500 RPM. Use 1/16 for short lines.
- **X/Y mode:** each move is slowed so neither axis goes over its own max speed and the
  path stays under `[printer]`'s. Corners are taken at up to `square_corner_velocity`.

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
| `gcode begin [xonly]` / `g LINE` / `gcode end` | G-code on the board: each `g` reply gives the `room` left; `busy` means send it again later. A `gcode_done` line reports the end |
| `axes x DRIVER ... [y DRIVER ...]` | Drivers and pins, as the config file gives them. Driver off. `axes` alone shows them |
| `cfg` | The saved config: `{"type":"cfg","saved":true,"axes":"...","text":"..."}`, or `"saved":false` |
| `cfg begin` / `cfg + LINE` / `cfg save AXES WORDS` | Save a config: its lines, then the `axes` words, which it also applies. Driver off |
| `cfg clear` | Forget the saved config. The Pico's default pins return at the next reset |
| `driver a4988` / `driver uln2003 half\|full` | One motor on the default pins (shortcuts for `axes`) |
| `xy on half\|full` / `xy off` | X/Y on the default pins (X: ULN2003, Y: A4988), or the A4988 alone |
| `pen up` / `pen down` / `pen US` | ESP32 with `[pen]`: move the pen servo, or set a pulse width (400-2600 us) to find its angles. `status` shows `pen` |
| `stop` | Ramp down to a stop, once the queued packets have run. On the ESP32 it also lifts the pen |
| `abort` | Stop pulses now. Position becomes uncertain; the driver stays on |
| `set NAME VALUE` | `speed`, `accel`, `start`, `batch_us`, `queue_us`, `a2`, `limit_us`. Applies to the next move |
| `params`, `status`, `zero`, `help` | Show settings or state, zero the position, list commands |
| `dry on` / `dry off` | Send pulses with the driver kept off |
| `bootsel` | Turn the driver off and reboot for flashing |

`position`
counts pulses, so it cannot detect a stalled motor.
