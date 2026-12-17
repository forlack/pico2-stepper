#!/usr/bin/env python3
"""Checks the C++ G-code reader (motion/gcode.cpp) against gcode.py: the same moves, speeds,
pauses, errors and counts. Replays every program tests/gcode_test.py parses, then random ones.
Needs build-test/gcode_cli (./test.sh builds it). No Pico."""
import math
import random
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))
import gcode
import gcode_test

CLI = HERE.parent / "build-test" / "gcode_cli"


def run_cpp(text, spm, max_speed, start_steps=0, x_only=False, y=None, path_speed=None, kinematics=None,
            max_segments=None, pen=False, pen_down=False):
    args = [str(CLI), repr(float(spm)), repr(float(max_speed)), str(int(start_steps)), str(int(x_only)),
            repr(float(path_speed or 0))]
    if y:
        args += [repr(float(y[0])), repr(float(y[1])), str(int(y[2]))]
    if pen:
        args.append("--pen")
    if pen_down:
        args.append("--pen-down")
    if max_segments:
        args += ["--segments", str(max_segments)]
    if kinematics:
        args += ["--wall", *(repr(float(v)) for v in (*kinematics.left, *kinematics.right, kinematics.segment))]
    out = subprocess.run(args, input=text.encode(), capture_output=True, check=True).stdout.decode()
    jobs, errors, slowed, summary = [], [], [], None
    for line in out.splitlines():
        kind, _, rest = line.partition(" ")
        if kind == "error":
            number, _, message = rest.partition(" ")
            errors.append((int(number), message))
        elif kind == "job":
            pause, pen = rest.split()
            jobs.append((float(pause), [], None if pen == "-" else pen))
        elif kind == "move":
            *steps, speed = rest.split()
            jobs[-1][1].append((*map(int, steps), float(speed)))
        elif kind == "slowed":
            slowed.append(int(rest))
        elif kind == "summary":
            skipped, too_short, end, end_y = rest.split()
            summary = (int(skipped), int(too_short), float(end), float(end_y))
    return jobs, errors, slowed, summary


def same(a, b):
    return a == b or math.isclose(a, b, rel_tol=1e-12, abs_tol=1e-12)


def compare(text, spm, max_speed, start_steps=0, x_only=False, y=None, path_speed=None, kinematics=None,
            max_segments=None, pen=False, pen_down=False):
    options = dict(kinematics=kinematics, max_segments=max_segments, pen=pen, pen_down=pen_down)
    p = gcode.parse(text, spm, max_speed, start_steps, x_only, y, path_speed, **options)
    jobs, errors, slowed, summary = run_cpp(text, spm, max_speed, start_steps, x_only, y, path_speed, **options)
    wall = kinematics and (*kinematics.left, *kinematics.right, kinematics.segment)
    where = (f"\n--- program ---\n{text[:400]}\n--- settings --- {spm} {max_speed} {start_steps} "
             f"{x_only} {y} {path_speed} wall={wall} segments={max_segments} pen={pen} {pen_down}")
    assert errors == p.errors, f"errors differ: {errors[:3]} vs {p.errors[:3]}{where}"
    assert len(jobs) == len(p.jobs), f"{len(jobs)} jobs vs {len(p.jobs)}{where}"
    for (pause, moves, pen_change), job in zip(jobs, p.jobs):
        assert same(pause, job.pause), where
        assert pen_change == job.pen, f"pen {pen_change} vs {job.pen}{where}"
        assert len(moves) == len(job.moves), f"{len(moves)} moves vs {len(job.moves)}{where}"
        for a, b in zip(moves, job.moves):
            assert a == b, f"move {a} vs {b}{where}"  # steps and speed, to the bit
    assert slowed == p.slowed, where
    assert summary[:2] == (p.skipped, p.too_short), f"{summary} vs {p.skipped} {p.too_short}{where}"
    assert same(summary[2], p.end) and (not y or same(summary[3], p.end_y)), where


def random_program(rng, xy, wall=False):
    lines = []
    for _ in range(rng.randint(1, 30)):
        kind = rng.random()
        number = lambda: rng.choice([f"{rng.uniform(-200, 200):.3f}", str(rng.randint(-50, 50)),
                                     f"{rng.uniform(-1, 1):.4f}", "0", ".5", "+2.", "-.25"])
        if kind < 0.45:
            words = [rng.choice(["G0", "G1", "g1", "G01", ""])]
            words.append("X" + number())
            if xy and rng.random() < 0.6:
                words.append("Y" + number())
            if rng.random() < 0.4:
                words.append("F" + rng.choice(["600", "1000", "0", "6000", "99999", "0.001", "-5"]))
            if rng.random() < 0.08:
                words.append(rng.choice(["Z1", "E2", "A3", "Q1", "X1"]))
            if rng.random() < 0.15:
                words.append(rng.choice(["Z1", "Z0", "Z-0.5", "Z5", "Z.2"]))
            lines.append(" ".join(w for w in words if w))
        elif kind < 0.55:  # the pen
            lines.append(rng.choice(["G0 Z5", "G1 Z-1", "Z0", "Z2", "G91 Z-3", "G90", "G92 Z0", "M3", "M3 S0",
                                     "M3 S1000", "M4 S255", "M5", "M5 X1", "M3 G1 X1", "G0 Z1 X3", "G92 Z1"]))
        else:
            lines.append(rng.choice([
                "G90", "G91", "G92 X0", "G92 X10 Y-3", "G10 L20 P0 X5", "G4 P250", "G4 S0.5",
                "G4 P-1", "G4", "G4 P10 S1", "G21", "G20", "G28", "G2 X1", "M2", "M3 S1000",
                "M84", "$H", "%", "", "; comment", "(only a comment)", "G1 (open", "N5 G0 X1*12",
                "G5", "M30", "F1200", "G0 G1 X1", "G4 P5 G92 X0", "X1 X2", "G0 X1 L2", "#1=2",
                "G38.2 X1", "G92", "G4 P7200000", "  g0   x 1 . 5", "G0 X1e3"]))
    return "\n".join(lines)


def main():
    if not CLI.exists():
        sys.exit(f"build {CLI} first: ./test.sh")
    # Every program the Python tests parse, with the same settings.
    recorded = []
    real = gcode_test.parse

    def recording(text, *args, **kwargs):
        recorded.append((text, args, kwargs))
        return real(text, *args, **kwargs)

    gcode_test.parse = recording
    gcode_test.main()
    for text, args, kwargs in recorded:
        compare(text, *args, **kwargs)

    rng = random.Random(1)
    for i in range(400):
        xy = i % 2 == 1
        spm = rng.choice([3200 / 30, 800 / 30, 4096 / 30, 100, 0.5])
        y = (rng.choice([16384 / 30, 3200 / 30, 50]), rng.choice([5, 50, 450]), rng.randint(-500, 500)) if xy else None
        compare(random_program(rng, xy), spm, rng.choice([1, 50, 450, 5000]), rng.randint(-1000, 1000),
                rng.random() < 0.3, y, rng.choice([None, 3, 40, 400]), pen=rng.random() < 0.5,
                pen_down=rng.random() < 0.2)
    # Wall plotters: cord lengths, pieces, the most pieces, and the pen.
    for i in range(300):
        spm = rng.choice([4096 / 62.83, 4096 / 30, 3200 / 40, 0.7])
        y = (rng.choice([spm, 4096 / 31.4, 800 / 40]), rng.choice([5, 30, 450]), rng.randint(-300, 300))
        left = (rng.uniform(-900, -50), rng.uniform(50, 900))
        right = (rng.uniform(50, 900), rng.choice([left[1], rng.uniform(50, 900)]))
        wall = gcode.WallPlotter(left, right, rng.choice([0.5, 2, 10, 37.5]))
        compare(random_program(rng, True), spm, rng.choice([5, 30, 450]), rng.choice([0, 0, rng.randint(-300, 300)]),
                False, y, rng.choice([None, 10, 400]), kinematics=wall, max_segments=rng.choice([None, 126, 3]),
                pen=rng.random() < 0.7)
    print(f"G-code cross tests passed: {len(recorded)} programs from gcode_test.py, 400 random ones and "
          "300 wall plotters")


if __name__ == "__main__":
    main()
