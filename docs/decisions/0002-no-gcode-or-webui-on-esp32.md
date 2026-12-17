# 0002 — No ASCII G-code Parser or Hosted Web UI on the ESP32

Status: accepted (2026-12-17)

## Context
After adopting Motion Protocol v1 (C1 Binary Cartesian + JSON), the ESP32 still carried `gcode.cpp` / `gcode_runner.cpp` for legacy `gcode begin`/`g LINE` commands, and it was still an open question whether the ESP32 should host a Web UI (as FluidNC does) or keep the UI host-side.

## Decision
1. Remove the ASCII G-code parser from the ESP32 build; replace `gcode_runner.*` on ESP32 with a pure-C1 `core/motion/motion_runner.*` (kinematics + segmenter + queue + hold/resume, zero string parsing).
2. Keep Web Studio purely host-side (no Web UI hosted on ESP32 flash), served over plain `http://localhost` or LAN HTTP so browsers can connect directly to `ws://motion.local/ws` and Web Serial.

## Why
Same split as Klipper: G-code import, simulation, and an interactive console run with zero constraints in the browser/host and compile straight into C1 binary frames. Dropping FluidNC-style embedded WebUI keeps all ESP32 flash and ~52 KB free heap dedicated to motion, WiFi stability, and future stored C1 jobs, while enabling fast UI iteration and rich image/canvas tooling.

## Alternatives
- **Keep G-code parser on ESP32:** duplicates host compiler, maintains two parallel motion paths, costs ~10.4 KB flash.
- **Host WebUI on ESP32 flash:** forces cramped static bundles, slow loads, and reflashing on UI edits.

## Consequences
- ESP32 binary shrank another 10.4 KB flash (`883 KB`) and 448 B DRAM (`165.5 KB`, 5.3 KB total DRAM freed since Grbl).
- `boards/pico/` keeps `gcode.cpp`/`gcode_runner.cpp` untouched; `host/dashboard.py` drops Pico/ASCII carryover (~360 lines removed) and streams C1 exclusively.
