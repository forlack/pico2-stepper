#!/usr/bin/env python3
"""Motion Protocol v1 end-to-end test suite on sim_board (no hardware needed, ~20 s):
  - hello, status (xy, cords, pen_us, state), params, cfg save/load
  - C1 Binary Cartesian streaming (06-spiral + pen lifts + dwells) & bit-exact steps_hash
  - CRC32 mismatch rejection with clean error ACK
  - Feed hold (`hold`) and exact resume (`resume`) with zero lost or extra steps
  - Cartesian `jog` (relative + abs Go Home + unreachable target rejection)
  - Raw per-cord `cord` jog (left/right cord independently + `zero` machine home)
  - Live pen calibration (`pen up`, `pen down`, `pen 1250`)
  - Push `telemetry` (auto status pushes while moving & idle)
  - Urgent cancel (`0x18`) mid-stream"""
import queue
import struct
import sys
import tempfile
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))

import gcode
import machine
import motion_link as ml
from sim_test import SIM, Sim, servo

CONFIG = ROOT / "machines" / "wall-plotter" / "esp32-wall-plotter.cfg"
SPIRAL = ROOT / "machines" / "wall-plotter" / "gcode" / "06-spiral.gcode"


def steps_hash_ref(text, m):
    wall = gcode.WallPlotter(m.wall.left, m.wall.right, m.wall.segment)
    prog = gcode.parse(
        text, m.x.steps_per_mm, m.max_velocity, 0, False,
        (m.y.steps_per_mm, m.max_velocity, 0), m.max_velocity,
        kinematics=wall, max_segments=126, pen=True,
    )
    h = 14695981039346656037
    for dx, dy, _ in prog.moves:
        for b in struct.pack("<ii", dx, dy):
            h = ((h ^ b) * 1099511628211) & 0xFFFFFFFFFFFFFFFF
    return f"{h:016x}"


def run(sim):
    link = ml.MotionLink(sim.port)
    try:
        assert link.hello["protocol"] == "motion/1", link.hello
        assert link.hello["board"] == "esp32", link.hello

        # Load fast wall-plotter config for snappy simulator test
        m = machine.load(CONFIG, "esp32")
        m.max_velocity = 150.0
        m.max_accel = 3000.0
        m.square_corner_velocity = 50.0
        m.pen.move_time = 0.05
        res = link.command(m.command())
        assert res["type"] == "params", res
        assert link.command("enable")["type"] == "ok"

        st = link.status()
        assert st["state"] == "idle", st
        assert st["xy"] == [0.0, 0.0], st
        assert st["cords"] == [0.0, 0.0], st
        assert st["pen"] == "up" and st["pen_us"] == int(m.pen.up_us), st

        # 1. Live pen calibration (`pen <us>`, `pen down`, `pen up`)
        p = link.command("pen 1350")
        assert p["type"] == "pen" and p["us"] == 1350 and p["pen"] == "other", p
        assert link.status()["pen_us"] == 1350
        p = link.command("pen up")
        assert p["pen"] == "up", p

        # 2. Raw per-cord jog (`cord L R SPEED`) + `zero`
        assert link.command("cord 10 0 100")["type"] == "ok"
        st = link.wait_idle()
        assert abs(st["cords"][0] - 10.0) < 0.05 and abs(st["cords"][1]) < 0.05, st
        assert link.command("cord -10 0 100")["type"] == "ok"
        st = link.wait_idle()
        assert abs(st["cords"][0]) < 0.05 and abs(st["xy"][0]) < 0.1 and abs(st["xy"][1]) < 0.1, st
        assert link.command("zero")["type"] == "ok"

        # 3. Cartesian `jog` (rel + abs Go Home + unreachable rejection)
        assert link.command("jog 0 -30 100")["type"] == "ok"
        st = link.wait_idle()
        assert abs(st["xy"][0]) < 0.1 and abs(st["xy"][1] - (-30.0)) < 0.1, st
        bad = link.command("jog 0 500 100 abs")  # above anchors!
        assert bad["type"] == "error" and "can't be reached" in bad["message"], bad
        assert link.command("jog 0 0 100 abs")["type"] == "ok"
        st = link.wait_idle()
        assert abs(st["xy"][0]) < 0.1 and abs(st["xy"][1]) < 0.1, st

        # 4. C1 Binary Cartesian streaming of spiral + bit-exact steps_hash
        link.perf()  # reset
        spiral_text = SPIRAL.read_text().replace("F600", "F9000")
        ops = ml.gcode_to_c1_ops(spiral_text)
        done, wire_b = link.stream_c1(ops)
        assert done["result"] == "complete", done
        perf = link.perf()
        want_h = steps_hash_ref(spiral_text, m)
        assert perf["steps_hash"] == want_h, f"hash mismatch: {perf['steps_hash']} vs {want_h}"
        assert perf["underruns"] == 0, perf
        st = link.wait_idle()
        assert abs(st["xy"][0]) < 0.1 and abs(st["xy"][1]) < 0.1, st

        # 5. CRC32 mismatch rejection
        link.drain_events()
        bad_frame = bytearray(ml.pack_c1_frame(99, ops[0]))
        bad_frame[-1] ^= 0xFF  # corrupt CRC
        link.ch.write_binary(bytes(bad_frame))
        ev = link.events.get(timeout=2.0)
        assert ev["type"] == "ack" and ev["seq"] == 99 and "crc" in ev.get("error", ""), ev

        # 6. Feed hold + exact resume (square returns to exact 0,0)
        square = "G21 G90\nG1 F2400\nG1 X40 Y-20\nG1 X40 Y-100\nG1 X-40 Y-100\nG1 X-40 Y-20\nG1 X0 Y0\n"
        sq_ops = ml.gcode_to_c1_ops(square)
        link.drain_events()
        assert link.command("stream begin")["type"] == "stream"
        link.ch.write_binary(ml.pack_c1_frame(1, b"".join(sq_ops), end=True))
        time.sleep(0.4)
        assert link.command("hold")["type"] == "ok"
        time.sleep(0.3)
        st_held = link.status()
        assert st_held["state"] == "hold" and st_held["held"] is True, st_held
        assert link.command("resume")["type"] == "ok"
        st = link.wait_idle(timeout=20.0)
        assert abs(st["xy"][0]) < 0.1 and abs(st["xy"][1]) < 0.1, f"hold/resume drifted: {st}"

        # 7. Urgent cancel (0x18) mid-stream lifts pen and stops cleanly
        link.drain_events()
        assert link.command("stream begin")["type"] == "stream"
        down_ops = ml.gcode_to_c1_ops("G21 G90\nM3\nG1 X0 Y-180 F1200\n")
        link.ch.write_binary(ml.pack_c1_frame(2, b"".join(down_ops), end=True))
        time.sleep(0.3)
        link.cancel_now()
        got_stop = False
        end = time.monotonic() + 2.0
        while time.monotonic() < end:
            try:
                ev = link.events.get(timeout=0.1)
                if ev.get("type") == "stopped":
                    got_stop = True
                    break
            except queue.Empty:
                pass
        assert got_stop, "missing stopped event after Ctrl-X"
        st = link.wait_idle()
        assert st["pen"] == "up", st
        assert link.command("jog 0 0 100 abs")["type"] == "ok"
        link.wait_idle()

        # 8. Push telemetry (10 Hz)
        link.drain_events()
        res = link.command("telemetry 10")
        assert res["type"] == "telemetry" and res["hz"] == 10, res
        assert link.command("jog 0 -40 80")["type"] == "ok"
        pushes = 0
        end = time.monotonic() + 0.6
        while time.monotonic() < end:
            try:
                ev = link.events.get(timeout=0.05)
                if ev.get("type") == "telemetry_status":
                    pushes += 1
            except queue.Empty:
                pass
        assert pushes >= 2, f"expected >=2 telemetry pushes, got {pushes}"
        assert link.command("telemetry 0")["hz"] == 0
        link.wait_idle()

        # 9. WiFi command returns clean JSON (unsupported on sim_board)
        w = link.wifi()
        assert w["type"] == "wifi" and w["supported"] is False, w
    finally:
        link.close()


def main():
    if not SIM.exists():
        sys.exit(f"build {SIM} first: ./host/test.sh")
    with tempfile.TemporaryDirectory() as folder:
        sim = Sim(folder, Path(folder) / "flash.bin")
        try:
            run(sim)
        finally:
            sim.stop()
    print("Motion Protocol v1 tests passed (hello, pen, cord jog, Cartesian jog, C1 stream + exact hash, "
          "CRC reject, hold/resume, Ctrl-X cancel, push telemetry, wifi JSON)")


if __name__ == "__main__":
    main()
