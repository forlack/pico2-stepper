#!/usr/bin/env python3
"""Checks the wall plotter maths in gcode.py (the same as core/motion/wall_plotter.cpp, which
gcode_cross_test.py checks) against the linkage simulator's (web/lib/kinematics/kinematics.js):
the same cord lengths, and the same point back from them. Needs node. No board."""
import json
import random
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import gcode

JS = HERE.parents[1] / "web" / "lib" / "kinematics" / "kinematics.js"
# The simulator's wall: spools at (-d/2, h) and (d/2, h), cords as spool turns x radius.
SCRIPT = """
const K = require(process.argv[1]);
const cases = JSON.parse(require('fs').readFileSync(0, 'utf8'));
const out = cases.map(([d, h, x, y]) => {
  const g = K.wallGeom({d, h, r: 1});
  const P = K.ik(g, x, y);
  const back = P.ok ? K.fk(g, P.a, P.b) : null;
  return P.ok ? [P.a * g.r, P.b * g.r, back.p[0], back.p[1]] : null;
});
console.log(JSON.stringify(out));
"""


def main():
    if not shutil.which("node"):
        print("kinematics JS test skipped: no node")
        return
    rng = random.Random(3)
    cases = []
    for _ in range(500):
        d, h = rng.uniform(200, 2000), rng.uniform(100, 1500)
        cases.append((d, h, rng.uniform(-0.45, 0.45) * d, rng.uniform(-1000, h - 5)))
    result = subprocess.run(["node", "-e", SCRIPT, str(JS)], input=json.dumps(cases), capture_output=True,
                            text=True, check=True)
    worst_cord = worst_back = 0.0
    for (d, h, x, y), js in zip(cases, json.loads(result.stdout)):
        # Home at the origin of the simulator's frame: anchors from home are the spools. The
        # point and anchors are rounded to float32 as the board's maths uses them; the JS is
        # double, so they agree within float32's rounding (a microstep of cord is ~15 um).
        wall = gcode.WallPlotter((-d / 2, h), (d / 2, h), 2)
        motors = wall.to_motors((x, y))
        assert js and motors, (d, h, x, y)
        cords = [float(motors[0] + wall.home[0]), float(motors[1] + wall.home[1])]
        worst_cord = max(worst_cord, *(abs(a - b) for a, b in zip(cords, js[:2])))
        back = wall.from_motors(motors)
        worst_back = max(worst_back, abs(float(back[0]) - js[2]), abs(float(back[1]) - js[3]))
    assert worst_cord < 0.001 and worst_back < 0.01, (worst_cord, worst_back)
    print(f"kinematics JS tests passed: {len(cases)} points, cord lengths within {worst_cord * 1000:.2f} um "
          f"and back within {worst_back * 1000:.2f} um")


if __name__ == "__main__":
    main()
