# 0001 — Retire Grbl 1.1 in favor of Motion Protocol v1 (C1 Binary Cartesian + JSON)

Status: accepted (2026-12-17)

## Context
The ESP32 controller originally spoke both Grbl 1.1 (for third-party senders) and a separate JSON command mode (for `host/dashboard.py`), switching modes on line prefix. Mode switching reset the runner, Grbl's 8-bit text model couldn't cleanly express calibration (`cord` jog, live `pen <us>`, NVS config, structured telemetry), and external tools like LightBurn/UGS aren't needed for this platform.

## Decision
Retire Grbl 1.1 (`core/control/grbl.*`) and raw TCP port 23. Standardize on **Motion Protocol v1** (`core/control/protocol.*`, `docs/PROTOCOL.md`) over WebSocket (`ws://motion.local/ws`) and USB serial: structured JSON for control/calibration/config/push telemetry, and **C1 Binary Cartesian** frames (`0x02 'M'`, 16 B/op, CRC32, credit ACKs) for streaming and future uploaded flash jobs.

## Why
A/B benchmarking on the real ESP32 over WiFi (`docs/TESTS.md`) showed C1 beat Grbl by +28% peak throughput (927 vs 725 seg/s), 63× fewer RX frames, 9–25× fewer ESP32 TX frames, 12× fewer TX bytes, and 3.2× less Core 1 CPU, while tying C2 (pre-computed motor moves) at 927 vs 931 seg/s.

## Alternatives
- **Keep Grbl 1.1:** simpler for LightBurn/UGS, but noisy over WiFi (1 `ok` per line), no sequence/CRC, awkward `$` hacks.
- **Batched ASCII (B):** cut WiFi frames, but hit a parsing ceiling at 826 seg/s (2.4× more CPU than C1).
- **Binary Motor Moves (C2):** lowest ESP32 CPU (13.9 µs/op), but 2.1× larger payloads on straight lines and saved files break whenever anchors or spool diameter are recalibrated.

## Consequences
- Frees ~4.9 KB static DRAM (`170.8 KB → 166.0 KB`) and removes dual-mode state bugs.
- Third-party Grbl senders (LightBurn, UGS) are no longer supported; our own Web Studio and `host/` tools own the UX.
- Keeping kinematics on-board lets saved C1 binary files survive wall-plotter recalibrations and generalize across machines (wall plotter, EggSpiralbot, future laser).
