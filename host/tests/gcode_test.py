#!/usr/bin/env python3
"""Tests the G-code reader. Needs no Pico or display."""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from gcode import MAX_ERRORS, PICO_MAX_SPEED, estimate, parse

SPM = 3200 / 30  # 1/16 microstepping, 30 mm per turn: not a whole number
MAX = 450


def good(text, **options):
    program = parse(text, options.pop("spm", SPM), options.pop("max_speed", MAX), **options)
    assert not program.errors, (text[:200], program.errors[:5])
    return program


def bad(text, word, line=1, **options):
    program = parse(text, SPM, MAX, **options)
    assert program.errors and program.errors[0][0] == line, (text[:200], program.errors[:5])
    assert word.lower() in program.errors[0][1].lower(), (text, program.errors)


def near(a, b, rel=1e-6):
    """Speeds come from single precision (gcode.py's float32, as the boards'): equal to the
    exact sums within about a part in 10 million. gcode_cross_test.py checks they match the
    C++ to the bit."""
    return abs(a - b) <= rel * max(1.0, abs(b))


def same_moves(moves, expected):
    return len(moves) == len(expected) and all(
        m[:-1] == e[:-1] and near(m[-1], e[-1]) for m, e in zip(moves, expected))


def total(program):
    return sum(steps for steps, _ in program.moves)


def main():
    # 30 mm is one turn. F is mm/min.
    p = good("G1 X30 F1000")
    assert same_moves(p.moves, [(3200, 1000 / 60 * SPM)]) and p.end == 30
    assert good("g0x30f1000 ; comment").moves == p.moves
    assert good("N10 G1 (a comment) X30 F1000*71").moves == p.moves
    assert good("%\n\nG21 G90 G1 X+30. F1000\nM2\nrubbish after the end").moves == p.moves
    assert same_moves(good("G0 X30").moves, [(3200, MAX * SPM)])
    assert same_moves(good("F600\nG1 X.3").moves, [(32, 10 * SPM)])
    assert same_moves(good("G0 X3 F600\nG1 X6\nX9\nX0 F1200").moves, [
        (320, 10 * SPM)] * 3 + [(-960, 20 * SPM)])

    # Absolute, relative, and starting somewhere else.
    assert total(good("G91\nG0 X10\nX10\nG90\nG0 X10")) == round(10 * SPM)
    assert [m[0] for m in good("G0 X0", start_steps=3200).moves] == [-3200]
    assert not good("G0 X30", start_steps=3200).moves
    assert [m[0] for m in good("G91\nG0 X30", start_steps=777).moves] == [3200]
    for code in ("G92 X0", "G10 L20 P0 X0", "G10 L20 X0"):
        p = good(f"G0 X30\n{code}\nG0 X30\nG0 X0")
        assert [m[0] for m in p.moves] == [3200, 3200, -3200] and p.end == 30, code
    assert total(good("G92 X100\nG0 X130")) == 3200

    # Rounding never adds up, however small the moves, either way.
    for size in (0.1, 0.05, 0.003, 0.0001):
        n = round(30 / size)
        for text in ("G1 F6000\nG91\n" + f"G1 X{size:g}\n" * n,
                     "G1 F6000\n" + "".join(f"G1 X{i * size:.6f}\n" for i in range(1, n + 1))):
            p = good(text)
            assert total(p) == 3200 and all(steps > 0 for steps, _ in p.moves), size
            assert len(p.moves) + p.too_short == n, size
    there_and_back = good("G91\n" + "G0 X0.0333\n" * 1000 + "G0 X-0.0333\n" * 1000)
    assert total(there_and_back) == 0

    # Limits: the user's, then the Pico's.
    p = good("G1 X10 F27000\nG1 X20 F27001\nG0 X30 F99999\nG1 X40 F60")
    assert p.slowed == [2, 3] and all(near(m[1], MAX * SPM) for m in p.moves[:3])
    assert near(max(m[1] for m in good("G0 X10", max_speed=1e6).moves), PICO_MAX_SPEED)

    # Pauses split the jobs.
    p = good("G4 P500\nG0 X3\nG4 S2\nG4 P0\nG0 X6")
    assert [(len(j.moves), j.pause) for j in p.jobs] == [(0, 0.5), (1, 2), (0, 0), (1, 0)]
    assert not good("").jobs and not good("; nothing\n(nothing)").jobs

    for text, word in (
            ("G1 X10", "needs an F"), ("X10", "no G0 or G1"), ("G0 X10 F0", "more than 0"),
            ("G0 X10 F-5", "more than 0"), ("G0 Y10", "only X"), ("G0 X1 Z1", "only X"),
            ("G1 X1 E1 F100", "only X"), ("G28", "home switch"), ("G28 X0", "home switch"),
            ("G2 X10 I5 F100", "arc"), ("G20", "inches"), ("M17", "buttons"),
            ("M18", "buttons"), ("M84", "buttons"), ("M104 S200", "M104"), ("G5", "G5"),
            ("G0.5 X1", "G0.5"), ("G10 L2 X0", "G10"), ("T0", "doesn't belong"), ("G0 X", "can't read"),
            ("G0 X1e5", "E"), ("G0 X--1", "can't read"), ("G0 Xnan", "can't read"),
            ("G0 Xinf", "can't read"), ("hello", "can't read"), ("G0 X1 X2", "twice"),
            ("G0 G4 P1", "only one"), ("G0 G1 X1", "only one"), ("G0 X1 P5", "doesn't belong"),
            ("G4", "either P"), ("G4 P1 S1", "either P"), ("G4 P-1", "either P"),
            ("G4 X1", "doesn't belong"), ("G4 S3601", "an hour"), ("G92", "X is missing"),
            ("G90 X1", "doesn't belong"), ("G0 X999999", "too long"), ("G1 X1 F0.1", "too slow"),
            ("G0 X1 (open", "bracket"), ("G0 X1 )", "bracket"), ("M2 X1", "doesn't belong"), ("$MD", "$ commands")):
        bad(text, word)
    bad("G0 X1\n\nG0 Y1", "only X", line=3)
    # A bad line does nothing, and later errors are still found.
    p = parse("G91 Y5\nG0 X10\nG0 X10\nG28", SPM, MAX)
    assert [n for n, _ in p.errors] == [1, 4] and total(p) == round(10 * SPM)
    assert len(parse("G28\n" * 1000, SPM, MAX).errors) == MAX_ERRORS

    # X only: skips other axes and M codes and counts them, but still refuses the rest.
    p = good("G10 L20 P0 X0 Y0 Z1\nG1 X0 Y0 F2000\nG1 Z1\nG1 X3 Y5 Z0\nM104 S200\nM84\nG92 E0\n$MD",
             x_only=True)
    assert [m[0] for m in p.moves] == [320] and p.skipped == 8
    for text, word in (("G28", "home switch"), ("G2 X1 Y1 I1 F100", "arc"), ("G20", "inches"),
                       ("G0 X1 P5", "doesn't belong"), ("G1 X1 Y1", "needs an F"),
                       ("G29", "G29")):
        bad(text, word, x_only=True)
    if len(sys.argv) > 1:  # a real file, read in full
        text = Path(sys.argv[1]).read_text()
        assert parse(text, SPM, MAX).errors, "a file with Y moves must be refused"
        p = good(text, x_only=True)
        seconds, top = estimate(p, 600 * SPM)
        print(f"{Path(sys.argv[1]).name}, X only: {len(p.moves)} moves in {len(p.jobs)} job(s), "
              f"{sum(abs(s) for s, _ in p.moves) / SPM:.1f} mm, ends at X{p.end:g}, "
              f"{p.too_short} under a microstep, {p.skipped} lines had parts skipped, "
              f"{seconds:.1f} s, up to {top / SPM:.1f} mm/s")

    # Times. Splitting a move must not change it. These match the Pico's, which end at
    # the last step, half a step (1 / sqrt(accel) seconds) before the estimate.
    def time(moves, accel=50000):
        program = good("")
        program.jobs = [type("J", (), dict(moves=moves, pause=0.0))()]
        return estimate(program, accel)

    for speed, pico in ((10000, 4.1955), (20000, 2.3955)):
        for length in (40000, 400, 80, 16, 8):
            seconds, top = time([(length, speed)] * (40000 // length))
            assert abs(seconds - 1 / math.sqrt(50000) - pico) < 0.0001, (speed, length, seconds)
            assert abs(top - speed) < 1e-6
    seconds, top = time([(100, 20000), (-100, 20000)])  # too short for full speed
    assert abs(seconds - 4 * math.sqrt(100 / 50000)) < 1e-9 and top < 2300
    p = good("G4 S1.5\nG0 X30\nG4 P500")
    assert estimate(p, 64000)[0] > 2 and estimate(good(""), 1000) == (0, 0)
    test_xy()
    print("G-code tests passed")


def test_xy():
    """X/Y: Y has twice X's microsteps per mm and half its max speed."""
    y = (2 * SPM, MAX / 2, 0)
    # G0 before any F: Y alone at its own max, X alone at X's
    p = good("G0 Y40\nG0 X-10\n", y=y)
    assert [m[:2] for m in p.moves] == [(0, 8533), (-1067, 0)], p.moves
    assert near(p.moves[0][2], MAX / 2 * SPM) and near(p.moves[1][2], MAX * SPM)
    p = good("G1 X30 Y40 F600\nG0 Y0\nG92 X0 Y0\nG0 X-10\n", y=y)
    assert [m[:2] for m in p.moves] == [(3200, 8533), (0, -8533), (-1067, 0)], p.moves
    assert all(near(m[2], 10 * SPM) for m in p.moves)  # F600 is 10 mm/s along the path
    assert abs(p.end - 20) < 0.01 and abs(p.end_y) < 1e-12  # G92 doesn't change where they end
    # A diagonal where Y would go over its max: the path is slowed so Y is at its max.
    p = good("G1 X100 Y100 F60000", y=y)
    assert p.slowed == [1] and abs(p.moves[0][2] / (MAX / 2 * math.sqrt(2) * SPM) - 1) < 1e-4
    bad("G0 Z5", "only X and Y", y=y)
    assert good("G0 X1 Y1 Z5 E2", y=y, x_only=True).skipped == 1
    # The estimate: a square has 4 stops at 0 corner speed, a straight line none.
    weight = SPM / (2 * SPM)
    square = good("G1 X10 F600\nY10\nX0\nY0", y=y)
    line = good("G1 X10 F600\nX20\nX30\nX40", y=y)
    a = 100 * SPM
    assert estimate(square, a, weight)[0] > estimate(line, a, weight)[0] + 0.2
    assert estimate(square, a, weight, corner=1e9)[0] < estimate(square, a, weight)[0]


if __name__ == "__main__":
    main()
