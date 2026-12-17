# Motion Protocol v1 (`motion/1`)

The native protocol spoken by the ESP32 firmware (`core/control/protocol.*`, `controller.*`,
`boards/esp32/src/net.*`) and PC simulator (`host/sim/sim_board.cpp`) over both:
- **WiFi WebSocket:** `ws://motion.local/ws` (or `ws://<ip>/ws`) — RFC 6455 text frames (JSON commands) and binary frames (C1 motion batches).
- **USB Serial:** UART0 at 115200 baud (same unified byte stream; no mode switching).

Grbl 1.1, raw TCP port 23, and on-board ASCII G-code parsing were retired on 2026-12-17
(see `docs/TESTS.md` and `docs/decisions/0001-motion-protocol-v1.md`). The ESP32 compiles
`core/motion/motion_runner.*` (pure C1 Binary Cartesian → on-board kinematics) with zero
ASCII G-code parser. G-code import, checking, and any console live in the host/Web Studio.

---

## 1. JSON Control & Telemetry (UTF-8 lines `\n`)

One text command per line in; one JSON object per line out.

### Handshake & Info
- Startup / `hello` → `{"type":"hello","protocol":"motion/1","board":"esp32"}`
- `help` → `{"type":"help","protocol":"motion/1","commands":"..."}`
- `params` → current machine config words, planner settings, and `"board":"esp32"`
- `perf` → `{"type":"perf","lines":N,"pieces":P,"parse_us":U,"line_max_us":M,"lead_min_us":L,"gap_max_us":G,"underruns":0,"moves_hash":"...","steps_hash":"..."}` (resets interval counters)

### Status & Push Telemetry
- `status` → `{"type":"status","state":"idle"|"run"|"hold"|"alarm","held":bool,"axes":"xy","moving":bool,"enabled":bool,"dry":bool,"position":steps_x,"position_y":steps_y,"position_certain":bool,"xy":[x_mm,y_mm],"cords":[l_mm,r_mm],"gcode_room":N,"stream_seq":S,"pen":"up"|"down"|"other"|"none","pen_us":us,...}`
- `telemetry <0..20>` → enables automatic status pushes at `<hz>` while moving/held and `1 Hz` while idle, plus immediate push on state transitions. Pushed messages use `"type":"telemetry_status"` so they never collide with explicit `status` request/response pairs.

### Motion, Calibration & Safety
- `enable` / `disable` / `dry on|off` → motor power and dry-run control.
- `zero` → zeroes machine motor coordinates at the current physical spot (refused while moving).
- `cord <L_mm> <R_mm> <speed_mm_s>` (or `cord <mm> <speed_mm_s>` on 1-axis) → **raw per-cord jog** bypassing Cartesian IK, for hooking up cords, checking wind direction, spool calibration, and pulling the pen to home; respects config speed/accel caps.
- `jog <x_mm> <y_mm> <speed_mm_s> [abs|rel]` → **Cartesian jog** through active kinematics (`rel` default; `jog 0 0 15 abs` = Go Home). Rejects unreachable targets immediately.
- `pen up|down|<400..2600>` → live servo control; replies `{"type":"pen","pen":"up"|"down"|"other","us":N}`.
- `hold` / `resume` → feed hold (brakes gracefully, keeps remaining moves in `MoveHistory`) and exact resume from the stopped microstep.
- `stop` / `abort` → controlled brake or immediate stop; flushes queued C1 batches and lifts the pen.
- **Urgent cancel byte (`0x18` / Ctrl-X)** (between frames) → instant stop + flush C1 batches + lift pen; emits `{"type":"stopped"}`.

### Machine Config (NVS)
- `axes <words...>` → apply config in RAM (without saving).
- `cfg` / `cfg get` → read saved config text and parsed words from NVS.
- `cfg begin` → `cfg + <line>` (repeat) → `cfg save <words...>` → apply and persist to NVS.
- `cfg clear` → erase saved config.

### WiFi (ESP32 NVS)
- `wifi` / `wifi status` → `{"type":"wifi","joined":bool,"ssid":"...","ip":"...","host":"motion.local","rssi":dBm,"channel":ch,"bw":20,"tx_dbm":9.5,"heap":B,"least_heap":B,"biggest_block":B,"ws_clients":N,"ping_misses":N,"rejoins":N,"restarts":N}`
- `wifi ssid <NAME>` / `wifi password <PASS>` → save credentials to NVS and join.
- `wifi rejoin` → force reconnect; `wifi stats` / `wifi reset` → WebSocket frame/byte counters.
- Unsolicited events: `{"type":"wifi_event","event":"joined"|"disconnected"|"rejoin"|"restart",...}`.

---

## 2. C1 Binary Cartesian Streaming (`0x02 'M'`)

High-throughput jobs (live WebSocket/USB streaming, and the future format for uploaded ESP32 flash
files) use packed little-endian binary frames carrying Cartesian ops straight into the board's
kinematics engine (`wall_plotter.cpp` or Cartesian), skipping ASCII parsing while keeping saved
files calibration-independent.

### Frame Layout
```
Offset  Size  Field
0       1     magic0 = 0x02 (STX)
1       1     magic1 = 0x4D ('M')
2       1     kind   = 2 (C1 Binary Cartesian)
3       1     flags  (bit 0 = 0x01: end of job after this batch)
4       2     seq    (uint16 LE, caller batch sequence number)
6       2     len    (uint16 LE, payload bytes: multiple of 16, <= 1536 = 96 ops)
8       len   payload: len / 16 packed BinCartesianOp records
8+len   4     crc32  (uint32 LE, IEEE CRC32 over bytes [2 .. 8+len-1])
```

### `BinCartesianOp` Record (16 bytes, little-endian `<BBHfff`)
| `op` | Meaning | `flags` | `x` | `y` | `feed` |
|---:|---|---|---|---|---|
| `1` | `MoveAbs` (linear) | bit 0: `has_feed` | target X (mm) | target Y (mm) | mm/min (if bit 0) |
| `2` | `RapidAbs` (rapid) | bit 0: `has_feed` | target X (mm) | target Y (mm) | mm/min (if bit 0) |
| `3` | `Pen` | `0` | `!= 0` down, `0` up | `0` | `0` |
| `4` | `Pause` (dwell) | `0` | seconds | `0` | `0` |
| `5` | `SetOrigin` (G92) | `0` | origin X (mm) | origin Y (mm) | `0` |
| `6` | `End` | `0` | `0` | `0` | `0` |

### Stream Lifecycle & Credit Flow Control
1. Optional `stream begin` → `{"type":"stream","room":512}` (frames also auto-start a stream if motors are enabled or dry-run is on).
2. Sender transmits batches (recommended: **64 ops = 1,024 B/frame**, at most **2 batches in flight**, sending the next batch when `room >= 160`).
3. Firmware verifies CRC32, drains ops into `GcodeRunner` in 1 ms slices, and emits **one JSON ACK per batch**:
   - `{"type":"ack","seq":S,"room":R,"ops":TOTAL}`
   - or `{"type":"ack","seq":S,"error":"crc mismatch"|"..." }`
4. After the final batch (`flags & 1` or `op=6` or `stream end`) finishes stepping to rest, the board emits:
   - `{"type":"stream_done","result":"complete"|"failed","ops":N,"seq":S,"message":"..."}`

Reference Python implementation: `host/motion_link.py`, CLI sender: `host/send.py`, test suite: `host/tests/protocol_test.py`.
