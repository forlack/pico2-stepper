# ESP32 firmware

The motion controller on an ESP32 dev board (ESP32-DevKitC, WROOM-32). It runs the same
core as the simulator (`../../core/control`, `../../core/motion`): the machine config, G-code parsed
on the board, the joined-move planner, and **step method D**, where a hardware timer
interrupt makes each step. It speaks the same serial commands as the Pico firmware, so
the dashboard (`../../host/dashboard.py`) works with it unchanged.

**Status:** it builds, and its core passes the end-to-end test on a simulated ESP32
(`../../host/tests/sim_test.py`). On 2026-12-15 it ran one 28BYJ-48 on a ULN2003 (GPIO 25, 26,
27, 14) on an ESP32 DevKit with a CH340 USB chip: saved config, jogs, G-code on the board,
Stop, Abort, a test run, closing the dashboard, Disable and the speed limits all worked.
Later that day the pen servo (GPIO 13) and the wall plotter's left cord worked too.
**X/Y (two motors at once) and the A4988 haven't run on an ESP32 yet.** For the wall plotter
(two ULN2003s and a servo) see `../../machines/wall-plotter/README.md`.

## Build and flash

Needs PlatformIO (`pio`). The first build downloads nothing more if the `espressif32`
platform is installed.

    cd boards/esp32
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

This matches `../../config/esp32-byj-uln2003.cfg`. Any four free pins work: unlike the
Pico, the ESP32 doesn't need them in a row.

**Pins an axis can use:** GPIO 4, 5, 13, 14, 16-19, 21-23, 25-27, 32 and 33. Not 6-11 (the
flash), 34-39 (inputs only), 1 and 3 (the USB serial), or 0, 2, 12 and 15 (they set the
boot mode). The firmware and the dashboard both check this (`../../core/control/esp32_pins.hpp`,
`BOARDS` in `../../host/machine.py`).

## First test

1. Flash, then plug in the ULN2003 board and motor.
2. `python3 ../../host/dashboard.py`. It finds the ESP32's USB serial port, or give it
   with `--port /dev/ttyUSB0`. It should log "Nothing is saved on this board yet".
3. **Edit config…** → Start from `esp32-byj-uln2003.cfg` → **Save to board**.
4. **Enable driver**, then try **Forward** with 1 turn: one slow turn.
5. G-code: `G1 X30 F300`, then `G0 X0`. That's one turn out and back at 5 mm/s
   (10 RPM). **Test run** first if you like: it sends the steps with the coils off.
6. Press reset and reconnect: it should say "Saved on the board" and send nothing.

## How it works

- `src/main.cpp`: a 10 MHz `gptimer` whose alarm interrupt calls `TimerStepper::on_timer()`,
  GPIO register writes (all four coils of a ULN2003 on GPIO 0-31 change at once), NVS for
  the saved config, and LEDC channel 0 for a pen servo (50 Hz, 14 bits; `[pen]` in the
  config, `pen up|down|US` in the terminal). `src/net.cpp`: every channel to a sender.
- Core 1: the controller's main loop (Motion Protocol v1 JSON control/telemetry, C1 binary
  Cartesian batches, planning, every 1 ms) and the step interrupt. Core 0 (`net.cpp`): USB
  serial (UART0, 115200), WiFi, and WebSocket at `ws://<board>/ws`, passed to and from core 1
  through two FreeRTOS stream buffers. Every channel carries the same Motion Protocol v1 stream
  (JSON lines + C1 binary frames); output goes to all clients.
- The planner is built with room for 3 axes and 256 planned moves (about 64 KB of RAM); the
  Pico's has 4 and 512. Static DRAM is ~166 KB, leaving ~52 KB of heap free with WiFi running.
  Check with `wifi`.
- 240 MHz (`sdkconfig.defaults`; ESP-IDF's default is 160). The app is about 893 KB, so the
  partition table is the 1.5 MB single-app one.

## WiFi

- `python3 host/wifi_setup.py` sends the network from `~/.config/motion/wifi` (two lines,
  `ssid=...` and `password=...`, made outside the repo) over USB as `wifi ssid` and
  `wifi password`, and prints the addresses once the board joins. The board keeps them in
  NVS (as plain text: no flash encryption), joins at every start, and rejoins after dropouts.
- The board answers to `motion.local` (mDNS). `http://motion.local/` says how to connect.
- `python3 host/dashboard.py --port ws://motion.local/ws` connects the dashboard directly over
  WiFi (or pick `ws://motion.local/ws` from the top dropdown).
- `python3 host/send.py FILE --port ws://motion.local/ws` compiles G-code to C1 Binary Cartesian
  frames (CRC32 + credit ACKs) and streams over WiFi or USB.
- `wifi` returns JSON health (signal, channel width, TX power, heap, clients, missed router
  pings, rejoins, WiFi restarts). `wifi rejoin` joins again; `wifi stats` / `wifi reset` report
  WebSocket frame/byte counters. The board pings its router every 2 s; every 3 misses it joins
  again, and after 3 failed rejoins or 20 s disconnected it restarts WiFi.
- **TX power and 3.3 V decoupling:** the firmware uses 20 MHz (`WIFI_BW_HT20`), `WIFI_PS_NONE`,
  strongest-AP scanning, and caps TX power with `esp_wifi_set_max_tx_power(44)` (snaps to
  9.5 dBm on the ESP32). On two CH340 ESP32-DevKitC boards, ESP-IDF's default 20 dBm (and
  12.5–15 dBm) stalled after 1–6 minutes of steady 10 Hz traffic across two routers and two
  ESP-IDF versions; 7.0 dBm (30 min across two runs) and 9.5 dBm (20 min) ran with zero drops
  and zero missed router pings. Adding a 100 µF electrolytic capacitor across `3V3` and `GND`
  further tightened worst-case WebSocket gaps (from 0.62 s to 0.48 s at 7.0 dBm).
- Opening the USB port restarts this board (its CH340's DTR/RTS wiring), and closing it
  may too: WiFi tests can't keep the USB port open without that restart.
- Limits: up to 40,000 steps/s for one axis. A 28BYJ-48 needs about 1,400.
