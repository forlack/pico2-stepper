#!/usr/bin/env python3
"""G-code speed on the real ESP32 (wall-plotter config saved on it): streams the spiral
(155 short lines) and five 230 mm lines over Grbl, then reads `$Perf`: parse time, the
slowest line, the least motion left in the step rings (the margin before an underrun),
and a fingerprint of every move, which must match gcode.py's plan to the bit. Then the
cost of one line that doesn't move. Runs the motors (or none, if unplugged): ask first.

  python3 host/tests/bench_esp32_gcode.py "label" [--port /dev/ttyUSB0]

Results: docs/FINDINGS.md, "ESP32 G-code speed"."""
import argparse
import struct
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE.parent))
import gcode
import machine
from grbl_send import GrblLink

CONFIG = ROOT / "machines" / "wall-plotter" / "esp32-wall-plotter.cfg"
SPIRAL = ROOT / "machines" / "wall-plotter" / "gcode" / "06-spiral.gcode"
LONG = "G21 G90\nG1 F900\nG1 X-120 Y-200\nG1 X120 Y-200\nG1 X0 Y0\nG1 X-120 Y-200\nG0 X0 Y0\n"


def fingerprints(text, m):
    """FNV-1a of gcode.py's moves, as GcodeRunner::take_fingerprints: (moves, steps only)."""
    wall = gcode.WallPlotter(m.wall.left, m.wall.right, m.wall.segment)
    program = gcode.parse(text, m.x.steps_per_mm, m.max_velocity, 0, False, (m.y.steps_per_mm, m.max_velocity, 0),
                          m.max_velocity, kinematics=wall, max_segments=126, pen=True)
    moves = steps = 14695981039346656037

    def mix(h, data):
        for b in data:
            h = ((h ^ b) * 1099511628211) & 0xFFFFFFFFFFFFFFFF
        return h

    for x, y, speed in program.moves:
        packed = struct.pack("<ii", x, y)
        moves, steps = mix(mix(moves, packed), struct.pack("<f", speed)), mix(steps, packed)
    return f"{moves:016x}", f"{steps:016x}"


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("label")
    parser.add_argument("--port", default="/dev/ttyUSB0")
    args = parser.parse_args()
    m = machine.load(CONFIG, "esp32")  # segment_length must match the board's saved config
    link = GrblLink(args.port)

    def perf():
        _, before = link.command("$Perf")
        line = [x for x in before if x.startswith("[PERF:")][0]
        return dict(kv.split("=") for kv in line[6:-1].split(","))

    perf()
    print(args.label)
    for name, text in (("spiral", SPIRAL.read_text()), ("long lines", LONG)):
        start = time.monotonic()
        errors = link.stream(text.splitlines())
        status = link.wait_idle(timeout=300)
        p = perf()
        want = fingerprints(text, m)
        print(f"  {name}: {p['lines']} lines, {p['pieces']} moves, parse {int(p['parse_us']) / 1000:.1f} ms, "
              f"slowest line {int(p['line_max_us']) / 1000:.1f} ms, least motion queued "
              f"{int(p['lead_min_us']) / 1000:.1f} ms, underruns {p['underruns']}, "
              f"moves match gcode.py: {p['moves_hash'] == want[0]}, "
              f"{time.monotonic() - start:.1f} s, ends at {status['mpos'][:2]}, errors {errors}")
    link.command("G21 G90 G1 F600")
    perf()
    for name, line in (("parse only", "G1 F600"), ("no move", "G1 X0 Y0")):
        link.stream([line] * 200)
        link.wait_idle()
        p = perf()
        print(f"  one line, {name} ({line}): {int(p['parse_us']) / int(p['lines']):.0f} us")
    link.close()


if __name__ == "__main__":
    main()
