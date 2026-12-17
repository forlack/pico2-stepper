# Web Studio Plan (Phase 2 & Phase 3)

Blueprint for building `web/lib/sender` and `web/studio/` on top of **Motion Protocol v1** (`docs/PROTOCOL.md`).

## Architectural Decisions (locked in 2026-12-17)
- **Host-side only — no Web UI on the ESP32.** Serve `web/` locally over plain `http://localhost` (or a LAN HTTP server) so browsers allow both direct `ws://motion.local/ws` (avoiding `https://` mixed-content blocks) and Web Serial USB.
- **No ASCII G-code parser on the ESP32.** The browser compiles G-code or vector paths into **C1 Binary Cartesian frames** (`0x02 'M'`, 16 B/op, IEEE CRC32, credit ACKs) and streams them to `ws://motion.local/ws` or Web Serial. Kinematics and calibration stay on the ESP32.
- **One app, multiple machines.** Wall plotter is first; keep machine-specific logic out of `web/lib/` so EggSpiralbot (2× A4988 + pen servo) and future Cartesian/laser machines plug into the same Studio via their board config.
- **No heavy build toolchain required** (plain ES modules / HTML / CSS preferred, matching `web/sim/linkages.html`).

---

## Module Layout

```
web/
  lib/
    kinematics/kinematics.js   # Existing: wall plotter + linkage IK/FK, tension & usable rect
    sender/                    # Phase 2: Motion Protocol v1 client + C1 binary encoder
      transports.js            #   WebSocketTransport (ws://...) & WebSerialTransport (USB)
      c1.js                    #   BinCartesianOp encoder, IEEE CRC32, frame packer, G-code -> C1
      client.js                #   MotionClient: JSON RPC, telemetry_status events, C1 credit streamer
    paths/                     # Phase 3: image trace, fills/hatch, simplify, ordering, hershey text
    gcode/                     # Phase 3: paths -> C1 ops (and optional G-code export), tool profiles
  studio/                      # Phase 2 + 3: the web app
    index.html
    ...
  sim/                         # Existing: standalone linkage simulator
```

Reference implementations already verified in this repo:
- Protocol wire spec: `docs/PROTOCOL.md`
- Python reference client + G-code→C1 compiler: `host/motion_link.py`
- Wall-plotter kinematics, tension & safe-zone math: `web/lib/kinematics/kinematics.js`
- Simulator canvas reference: `web/sim/linkages.html`
- Wall-plotter config & test drawings: `machines/wall-plotter/esp32-wall-plotter.cfg`, `machines/wall-plotter/gcode/*.gcode`

---

## Phase 2 Deliverables (for the UI Agent)

### 1. `web/lib/sender/` — Motion Protocol v1 JS Library
- **`transports.js`:**
  - `WebSocketTransport(url)`: opens `ws://motion.local/ws` (`binaryType = 'arraybuffer'`), sends UTF-8 strings (text frames) and `Uint8Array` (binary frames), buffers newline-delimited JSON replies.
  - `WebSerialTransport()`: Web Serial API (`115200`, `dtr/rts` handling) carrying the exact same byte stream.
- **`c1.js`:**
  - `crc32(bytes)` (standard IEEE CRC32 matching `proto::crc32_update` and `zlib.crc32`).
  - `packC1Op(op, x, y, feed, hasFeed)` → 16-byte `Uint8Array` (`<BBHfff` little-endian; ops `1..6`).
  - `packC1Frame(seq, payloadBytes, end=false)` → `0x02 'M' kind=2 flags seq len payload crc32`.
  - `gcodeToC1Ops(text, startXY, startPenDown)` → compiles `G0/G1/G4/G21/G90/G91/G92/G10 L20/Z/M3/M4/M5/M2/M30` into C1 ops (same semantics as `host/motion_link.py`).
- **`client.js` (`MotionClient`):**
  - Connects, sends `hello` + `params` + `cfg` + `wifi` + `telemetry 10`.
  - Routes unsolicited events (`telemetry_status`, `ack`, `stream_done`, `finished`, `stopped`, `wifi_event`) cleanly to listeners without colliding with command request/response promises.
  - Exposes typed methods: `enable()`, `disable()`, `setDry(on)`, `zero()`, `cord(lMm, rMm, speedMmS)`, `jog(x, y, speedMmS, abs)`, `pen(up|down|us)`, `hold()`, `resume()`, `stop()`, `abort()`, `cancelNow()` (`0x18`), `saveConfig(cfgText, words)`, `getWifi()`, `setWifi(ssid, pass)`, `getPerf()`, and `streamC1(ops, { maxOps: 64, maxInFlight: 2, onProgress })`.
- **Simulator Dev Bridge (`host/sim_ws_bridge.py` or small Node script):**
  - Bridges `ws://localhost:8765/ws` ↔ `host/build-test/sim_board` PTY so Studio can be developed and E2E-tested against the real C++ ESP32 simulator with zero hardware attached.

### 2. `web/studio/` — Studio Shell (Connect, Preview, Calibrate, Run)
- **Top Bar (always visible):**
  - Connection control: editable WebSocket URL (default `ws://motion.local/ws`) + **USB (Web Serial)** button + Connect/Disconnect.
  - Live status pill (`Idle` / `Run` / `Hold` / `Alarm`), live `(X, Y)` mm + Cord `(L, R)` mm + Pen state/µs, WiFi RSSI & heap badge.
  - Always-accessible safety controls: **Motors On/Off**, **Hold / Resume**, **Stop**, **E-Stop (`0x18`)**.
- **Live Wall Preview Canvas (main viewport, powered by `web/lib/kinematics/kinematics.js`):**
  - Draws wall frame, left/right anchor spools from active board config, live cords, gondola + pen tip (pen up/down indicator), and **string-tension / accuracy safe-zone overlay + largest usable rectangle**.
  - Renders loaded toolpath (pen-down strokes vs travel moves), flags any unreachable or low-tension segments before running, supports **dry-run animation scrubber**, and tracks the **live gondola position + completed path** from `telemetry_status` while plotting.
  - Falls back to a clean Cartesian bed view when `kinematics != wallplotter`.
- **Calibrate & Setup Tab (physical wall-plotter bring-up):**
  - **Cords & Motor Direction:** Left Cord `− / +` and Right Cord `− / +` step buttons (`cord L R SPEED`, selectable mm step) + 1-click **Reverse Left / Reverse Right** (reverses coil pin order in config and saves to NVS).
  - **Spool Calibration (`rotation_distance`):** Command a known pull (e.g. `100 mm`), enter actual ruler-measured travel → computes exact `rotation_distance` and saves to NVS.
  - **Pen Servo Calibration:** Live pulse-width slider (`400..2600 µs` calling `pen <us>`), **Set Up** / **Set Down** buttons, tap-cycle test, and `move_time` delay input → saves to NVS.
  - **Wall Geometry & Home:** Edit `left_anchor` / `right_anchor` / `segment_length`, Cartesian X/Y jog pad (`jog`), **Zero Home (`zero`)**, **Go Home (`jog 0 0 speed abs`)**, and 1-click built-in calibration test patterns (pen tap test, 100 mm cross, 100 mm square) to verify scale & squareness.
  - **Config & WiFi Drawer:** Raw `.cfg` editor + Load/Save NVS (`cfg begin`/`cfg +`/`cfg save`) + WiFi credentials/health.
- **Run & Console Tab:**
  - Drag-and-drop / open `.gcode` file (plus quick-load buttons for `machines/wall-plotter/gcode/*.gcode`), preview on the wall canvas, job stats (ops, C1 payload bytes, estimated time), **Dry Run** toggle, **Run (C1)** button with live batch/op progress bar.
  - **Klipper-style Console:** type either G-code (`G1 X20 Y-30 F900`, `M3`, `M5` — compiled to C1 on the fly) or native Motion v1 commands (`status`, `wifi`, `perf`, `cord`, `jog`, `pen 1350`) with structured response log.

---

## Phase 3 (Follow-on, after Phase 2 works on hardware)
- Port and modernize `~/Programming/EggSpiralbot/plotter.html` (image tracing, fills/hatching, simplify, path ordering) and `hershey.js` stroke fonts into `web/lib/paths/` and `web/lib/gcode/`, plugged into a **Design** tab in `web/studio/` that feeds straight into the Wall Preview & C1 Run pipeline.
- Add standalone uploaded C1 jobs on ESP32 flash (LittleFS) and EggSpiralbot firmware migration (2× A4988 + pen servo).
