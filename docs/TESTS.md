# Test & Benchmark Results

## 1. Protocol A/B Benchmark on Real ESP32 over WiFi (2026-12-17)

**Hardware:** ESP32-DevKitC (ESP32-D0WD-V3, 240 MHz, `9.5 dBm` TX cap, `100 µF` decoupling cap on `3V3`/`GND`), connected to `"Ender-IoT"` (channel 6, 20 MHz, ~`-37 dBm`), WebSocket `ws://motion.local/ws`.

All four streaming variants ran back-to-back in a single firmware build on the same WiFi session, verified for zero underruns and bit-identical motor steps (`steps_hash`):

- **A — Grbl 1.1 (baseline):** 1 ASCII G-code line → 1 `ok\r\n` reply, 4 KB char-counting, `?` polling.
- **B — Batched ASCII G-code:** up to 64 G-code lines per WS binary frame + CRC32 → 1 credit ACK per batch.
- **C1 — Binary Cartesian (kinematics on ESP32):** 16 B/op (`op, flags, float x, y, feed`), up to 64 ops/frame + CRC32 → 1 credit ACK per batch.
- **C2 — Binary Motor Moves (kinematics on host):** 12 B/move (`int32 dx, dy, float speed`), up to 64 moves/frame + CRC32 → 1 credit ACK per batch.

### Workload 1: High-Speed Dense Stress (`4,005 × 0.25 mm` segments @ `400 mm/s`, `4,041` motor moves)

| Variant | Wall (s) | Seg/s | Wire Bytes | ESP RX Frames | ESP TX Frames | ESP TX Bytes | Core 1 CPU | µs/op | Max µs | Lead (ms) | Underruns | Stop Latency | Steps Exact |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| **A (Grbl 1.1)** | 5.57 | 725.3 | 83,092 | 4,029 | 568 | 18,964 | 1,003.6 ms | 250.3 | 1,466 | 74.3 | 0 | 20.1 ms | True |
| **B (Batched ASCII)** | 4.89 | 826.4 | 83,826 | 64 | 65 | 1,597 | 757.1 ms | 188.9 | 989 | 77.7 | 0 | 15.0 ms | True |
| **C1 (Binary Cartesian)** | **4.36** | **927.2** | 64,836 | **64** | **65** | **1,597** | **315.2 ms** | **78.7** | 872 | 77.7 | 0 | **14.1 ms** | True |
| **C2 (Binary Motor)** | 4.34 | 930.9 | 49,260 | 65 | 66 | 1,547 | 56.4 ms | 13.9 | 769 | 77.7 | 0 | 20.2 ms | True |

### Workload 2: Dense Stress (`3,005 × 0.4 mm` segments @ `400 mm/s`, `3,051` motor moves)

| Variant | Wall (s) | Seg/s | Wire Bytes | ESP RX Frames | ESP TX Frames | ESP TX Bytes | Core 1 CPU | µs/op | Stop Latency | Steps Exact |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| **A (Grbl 1.1)** | 5.64 | 541.0 | 62,547 | 3,029 | 723 | 15,268 | 864.9 ms | 287.4 | 41.0 ms | True |
| **B (Batched ASCII)** | 4.82 | 632.5 | 63,101 | 49 | 49 | 1,220 | 513.5 ms | 170.7 | 16.7 ms | True |
| **C1 (Binary Cartesian)** | **4.85** | **629.4** | 48,644 | **48** | **48** | **1,195** | **252.9 ms** | **84.1** | 33.0 ms | True |
| **C2 (Binary Motor)** | 4.84 | 630.2 | 37,188 | 49 | 49 | 1,151 | 56.5 ms | 18.5 | 21.7 ms | True |

### Workload 3: Medium Dense (`2,005 × 0.5 mm` segments @ `200 mm/s`, `2,037` motor moves)

| Variant | Wall (s) | Seg/s | Wire Bytes | ESP RX Frames | ESP TX Frames | ESP TX Bytes | Core 1 CPU | µs/op | Steps Exact |
|---|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| **A (Grbl 1.1)** | 7.23 | 281.7 | 41,651 | 2,028 | 837 | 11,393 | 609.7 ms | 303.5 | True |
| **B (Batched ASCII)** | 7.23 | 281.9 | 42,014 | 33 | 34 | 822 | 353.1 ms | 175.7 | True |
| **C1 (Binary Cartesian)** | 7.23 | 281.7 | 32,464 | **33** | **34** | **822** | **199.6 ms** | **99.4** | True |
| **C2 (Binary Motor)** | 7.21 | 282.4 | 24,828 | 33 | 33 | 779 | 40.9 ms | 20.1 | True |

### Workload 4: Realistic Wall Plotter (`06-spiral` + five `230 mm` straight lines + pen lifts @ `100 mm/s`, `156` ops → `441` motor moves)

| Variant | Wall (s) | Wire Bytes | ESP RX Frames | ESP TX Frames | ESP TX Bytes | Core 1 CPU | µs/op | Steps Exact |
|---|---:|---:|---:|---:|---:|---:|---:|:---:|
| **A (Grbl 1.1)** | 21.49 | 3,056 | 158 | 10 | 677 | 38.8 ms | 242.4 | True |
| **B (Batched ASCII)** | 21.61 | 3,092 | 4 | 5 | 102 | 19.9 ms | 124.4 | True |
| **C1 (Binary Cartesian)** | **21.50** | **2,532** | **4** | **4** | **100** | **14.2 ms** | **89.4** | True |
| **C2 (Binary Motor)** | 21.46 | 5,376 | 8 | 8 | 196 | 4.7 ms | 10.7 | True |

### Key Findings & Protocol Decision
- **C1 (Binary Cartesian)** won clearly and became **Motion Protocol v1** (`core/control/protocol.hpp`, `protocol.cpp`):
  - **+28% peak throughput** over Grbl (`927` vs `725` seg/s), **63× fewer RX frames**, **9–25× fewer ESP32 WiFi TX frames**, **12× fewer ESP32 TX bytes**, and **3.2× less Core 1 CPU** (`78.7` vs `250.3` µs/op).
  - **+12% peak throughput** and **2.4× less CPU** over Batched ASCII (B), which hit an ASCII-parsing ceiling at `826` seg/s.
  - **Tied C2** on peak throughput (`927` vs `931` seg/s, 0.4% apart) while producing **2.1× smaller payloads** on realistic drawings with straight lines (`2,532` vs `5,376` B) and keeping all machine calibration/kinematics on the ESP32 so uploaded binary files survive recalibration.
- Retiring Grbl (`grbl.*`) and raw TCP port 23 also **freed ~4.9 KB of static DRAM** on the ESP32 (`170,848 B` → `165,976 B`).

---

## 2. Motion Protocol v1 Verification Suite (2026-12-17)

| Suite | Target | Result |
|---|---|---|
| `host/test.sh` (machine, gcode_runner, kinematics, number, gcode_cross, kinematics_js, saved_config, planner, path, multi) | PC | PASS |
| `host/tests/protocol_test.py` (`hello`, `pen <us>`, `cord` jog, Cartesian `jog`, C1 stream + exact `steps_hash`, CRC32 reject, `hold`/`resume`, `0x18` cancel, push `telemetry`, `wifi` JSON) | `sim_board` | PASS |
| `host/tests/sim_test.py` (dashboard + simulated ESP32 + C1 binary streaming + saved config + wall plotter + pen) | `sim_board` | PASS |
| `host/tests/dashboard_test.py` (Pico dashboard regression) | Fake Pico | PASS |
| `boards/pico/build.sh` | Pico 2 (RP2350) | PASS |
| `cd boards/esp32 && pio run` | ESP32-WROOM-32 | PASS (`165,976 B` DRAM, `893,443 B` flash) |
| Live WiFi end-to-end (`ws://motion.local/ws`: `hello`, `wifi`, NVS `cfg save`, `pen 1350`, `cord ±5 mm`, `jog Y-15`, `jog 0 0 abs`, `host/send.py 02-square.gcode`) | Real ESP32 (`c8:f0:9e:f2:8b:d4`) | PASS (`25.14 s`, `172 B` wire, `xy=[0,0]`, `late_steps=0`, min heap `47,328 B`) |
