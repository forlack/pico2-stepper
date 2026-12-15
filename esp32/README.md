# ESP32 firmware

The motion controller on an ESP32 dev board (ESP32-DevKitC, WROOM-32). It runs the same
core as the simulator (`../cpp/core`, `../cpp/motion`): the machine config, G-code parsed
on the board, the joined-move planner, and **step method D**, where a hardware timer
interrupt makes each step. It speaks the same serial commands as the Pico firmware, so
the dashboard (`../cpp/dashboard.py`) works with it unchanged.

**Status:** it builds, and its core passes the end-to-end test on a simulated ESP32
(`../cpp/tests/sim_test.py`). On 2026-12-15 it ran one 28BYJ-48 on a ULN2003 (GPIO 25, 26,
27, 14) on an ESP32 DevKit with a CH340 USB chip: saved config, jogs, G-code on the board,
Stop, Abort, a test run, closing the dashboard, Disable and the speed limits all worked.
**X/Y and the A4988 haven't run on an ESP32 yet.**

## Build and flash

Needs PlatformIO (`pio`). The first build downloads nothing more if the `espressif32`
platform is installed.

    cd esp32
    pio run              # build
    pio run -t upload    # flash over USB

Before flashing: turn motor power off and close the dashboard. Flashing and resets
leave the pins floating for a moment, so an A4988's EN needs a 10k pull-up to 3.3 V, as on
the Pico. A ULN2003 board's inputs pull themselves low, so its coils stay off.

## Wiring: one 28BYJ-48 on a ULN2003 board

| ULN2003 board | ESP32 DevKit |
|---|---|
| IN1, IN2, IN3, IN4 | GPIO 25, 26, 27, 14 (next to each other on the left header) |
| + (5-12 V) | 5V / VIN (the USB's 5 V) |
| - | GND |

This matches `../cpp/config/esp32-byj-uln2003.cfg`. Any four free pins work: unlike the
Pico, the ESP32 doesn't need them in a row.

**Pins an axis can use:** GPIO 4, 5, 13, 14, 16-19, 21-23, 25-27, 32 and 33. Not 6-11 (the
flash), 34-39 (inputs only), 1 and 3 (the USB serial), or 0, 2, 12 and 15 (they set the
boot mode). The firmware and the dashboard both check this (`../cpp/core/esp32_pins.hpp`,
`BOARDS` in `../cpp/machine.py`).

## First test

1. Flash, then plug in the ULN2003 board and motor.
2. `cd ../cpp && python3 dashboard.py`. It finds the ESP32's USB serial port, or give it
   with `--port /dev/ttyUSB0`. It should log "Nothing is saved on this board yet".
3. **Edit config…** → Start from `esp32-byj-uln2003.cfg` → **Save to board**.
4. **Enable driver**, then try **Forward** with 1 turn: one slow turn.
5. G-code: `G1 X30 F300`, then `G0 X0`. That's one turn out and back at 5 mm/s
   (10 RPM). **Test run** first if you like: it sends the steps with the coils off.
6. Press reset and reconnect: it should say "Saved on the board" and send nothing.

## How it works

- `src/main.cpp` is the only ESP32-specific code: UART0 at 115200 for the commands, a
  10 MHz `gptimer` whose alarm interrupt calls `TimerStepper::on_timer()`, GPIO register
  writes (all four coils of a ULN2003 on GPIO 0-31 change at once), and NVS for the saved
  config.
- Everything runs on core 1: the main loop (commands and planning, every 1 ms) and the
  step interrupt. Core 0 is free for WiFi later.
- The planner is built with room for 3 axes and 256 planned moves (about 64 KB of RAM);
  the Pico's has 4 and 512. The whole firmware uses about a third of the RAM.
- Limits: up to 40,000 steps/s for one axis. A 28BYJ-48 needs about 1,400.
