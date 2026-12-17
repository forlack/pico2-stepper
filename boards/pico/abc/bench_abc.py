#!/usr/bin/env python3
"""Compare ways to make steps:
  A   PIO batches of evenly spaced steps
  A2  A, but one batch can cover several moves
  B   interval/add/count, one TIMER1 alarm per step
  C   the same packets as B, with PIO timing each step
  D   Klipper-style compression of step times, and a lean SysTick interrupt
A+ and A2+ use both cores: look-ahead on core 0, packing and output on core 1.

Needs the separate firmware: ./build.sh flash. TURN MOTOR POWER OFF FIRST. That
firmware holds EN off and cannot turn the driver on.

Usage: bench_abc.py quick [--gcode FILE] [--modes A,A2,D] --step-wire-unplugged
           (the main test at 10 us: A, A2, A+ and A2+ unless you choose others)
       bench_abc.py check | real [--gcode FILE] | limits
       bench_abc.py single | short | steponly --step-wire-unplugged

`quick`, `single`, `short` and `steponly` use pulses far too fast for a driver, so unplug the STEP wire as well.
"""
import argparse
import csv
import json
import math
import re
import statistics
import sys
import time
from pathlib import Path

import serial
from serial.tools import list_ports

CLOCK = 150e6
PER_MM = 80            # 1/16 microstepping, 20 tooth GT2 pulley
ACCEL = 3000 * PER_MM  # 3,000 mm/s^2
CORNER = 5 * PER_MM    # 5 mm/s, Klipper's default square corner velocity
MAX_MOVES = 4096
MODES = ("A", "A2", "B", "C", "D")
OUTPUT = Path(__file__).resolve().parent.parent / "benchmarks"


class Pico:
    def __init__(self):
        ports = [p.device for p in list_ports.comports() if p.vid == 0x2E8A]
        if len(ports) != 1:
            sys.exit(f"expected one Pico serial port, found {ports}")
        self.s = serial.Serial(ports[0], 115200, timeout=0.2, exclusive=True)
        time.sleep(0.3)
        self.s.reset_input_buffer()
        status = self.ask("status", "status")
        if status.get("firmware") != "abc_bench" or not status["driver_off"]:
            sys.exit("This is not the A/B/C firmware with the driver off. Run ./build.sh flash")

    def ask(self, command, kind, timeout=5):
        self.s.write((command + "\n").encode())
        end = time.monotonic() + timeout
        buffer = b""
        while time.monotonic() < end:
            buffer += self.s.readline()
            if buffer.endswith(b"\n"):
                message, buffer = json.loads(buffer), b""
                if message["type"] != kind:
                    raise RuntimeError(f"{command[:60]}: {message}")
                return message
        raise TimeoutError(command[:60])

    def load(self, moves):
        assert 0 < len(moves) <= MAX_MOVES, len(moves)
        self.ask("clear", "ok")
        for i in range(0, len(moves), 8):
            self.ask("m " + " ".join(f"{v:.7g}" for m in moves[i:i + 8] for v in m), "ok")

    def config(self, accel=ACCEL, corner=CORNER, tolerance=2, buffer=20000):
        self.ask(f"cfg {accel:.9g} {corner:.9g} {tolerance} {buffer}", "ok")

    def calibrate(self):
        rough = self.ask("idle 5000000", "idle")["spin_us"]
        self.per_second = round(5e12 / rough)
        runs = [self.ask(f"idle {self.per_second}", "idle") for _ in range(5)]
        times, times1 = ([r[name] for r in runs] for name in ("spin_us", "spin1_us"))
        self.idle = statistics.median(times) / self.per_second
        self.idle1 = statistics.median(times1) / self.per_second
        print(f"Idle loop: core 0 {times} us, core 1 {times1} us")

    def run(self, mode, total, spin_s=1.0):
        iterations = round(self.per_second * spin_s)
        # A slow failure can hold up the loop, so allow plenty of time.
        cores = " 2" if mode.endswith("+") else ""
        r = self.ask(f"run {mode.rstrip('+')} {total} {iterations}{cores}", "result", timeout=90)
        r["mode"] = mode
        r["cpu_load_pct"] = (round(100 * (1 - self.idle * iterations / r["spin_us"]), 3)
                             if r["spin_valid"] else None)
        r["cpu1_load_pct"] = (round(100 * (1 - self.idle1 * iterations / r["spin1_us"]), 3)
                              if r["spin1_valid"] else None)
        r["good"] = r["result"] == "complete" and r["edges"] == r["steps"] > 0
        r["moves_per_s"] = round(total / r["planned_s"], 1)
        r["steps_per_s"] = round(r["steps"] / r["planned_s"], 1)
        r["packets_per_s"] = round(r["packets"] / r["planned_s"], 1)
        # Measured work inside the step or DMA interrupt, without entry and exit.
        r["isr_cycles_per_step"] = round(r["isr_cycles"] / max(1, r["edges"]), 1)
        r["isr_pct"] = round(100 * r["isr_cycles"] / CLOCK / r["planned_s"], 3)
        r["refill_pct"] = round(100 * r["refill_cycles"] / CLOCK / r["planned_s"], 3)
        return r


def circle(radius_mm, segment_mm, speed_mm_s):
    n = round(2 * math.pi * radius_mm / segment_mm)
    points = [(radius_mm * PER_MM * math.cos(2 * math.pi * i / n),
               radius_mm * PER_MM * math.sin(2 * math.pi * i / n)) for i in range(n + 1)]
    return [(b[0] - a[0], b[1] - a[1], speed_mm_s * PER_MM) for a, b in zip(points, points[1:])]


def read_gcode(path, speed_mm_s):
    """X/Y lines only. Pen lifts, curves and the file's own feed rates are left out."""
    x = y = 0.0
    moves = []
    for line in path.read_text(errors="replace").splitlines():
        line = line.split(";")[0]
        words = dict((k.upper(), float(v)) for k, v in
                     re.findall(r"([A-Za-z])\s*(-?\d*\.?\d+)", line))
        if words.get("G") in (10, 92):  # new zero: no movement
            x, y = words.get("X", x), words.get("Y", y)
        elif words.get("G") in (0, 1):
            new_x, new_y = words.get("X", x), words.get("Y", y)
            if math.hypot(new_x - x, new_y - y) > 1e-4:
                moves.append(((new_x - x) * PER_MM, (new_y - y) * PER_MM, speed_mm_s * PER_MM))
            x, y = new_x, new_y
        if len(moves) == MAX_MOVES:
            break
    return moves


def workloads(gcode):
    fast = 200 * PER_MM
    jobs = {f"{mm} mm lines, 200 mm/s": [(mm * PER_MM, 0, fast)] for mm in (1, 0.5, 0.2, 0.1)}
    jobs["circle r10, 0.2 mm, 100 mm/s"] = circle(10, 0.2, 100)
    jobs["circle r2, 0.1 mm, 50 mm/s"] = circle(2, 0.1, 50)
    jobs["1 mm reversals"] = [(PER_MM, 0, fast), (-PER_MM, 0, fast)]
    if gcode:
        moves = read_gcode(gcode, 100)
        lengths = sorted(math.hypot(m[0], m[1]) / PER_MM for m in moves)
        print(f"G-code: {gcode.name}, first {len(moves)} X/Y moves, median "
              f"{lengths[len(lengths) // 2]:.3f} mm, run at up to 100 mm/s")
        jobs["real G-code, 100 mm/s"] = moves
    return jobs


def save(name, rows):
    OUTPUT.mkdir(exist_ok=True)
    fields = list(dict.fromkeys(key for row in rows for key in row))
    with (OUTPUT / name).open("w", newline="") as file:
        writer = csv.DictWriter(file, fields)
        writer.writeheader()
        writer.writerows(rows)
    print("Saved", OUTPUT / name, flush=True)


HEADER = (f"{'mode':>4} {'tol':>3} {'steps/s':>8} {'moves/s':>8} {'pkts/s':>7} {'load %':>7} "
          f"{'isr %':>6} {'isr cyc/step':>12} {'jitter p99.9/max':>17} {'packing max':>11} "
          f"{'total p99.9':>11} {'queue B':>7} {'min buf ms':>10}  result")


def show(r, tolerance):
    load = "invalid" if r["cpu_load_pct"] is None else f"{r['cpu_load_pct']:.2f}"
    print(f"{r['mode']:>4} {tolerance:3} {r['steps_per_s']:8,.0f} {r['moves_per_s']:8,.0f} "
          f"{r['packets_per_s']:7,.0f} {load:>7} {r['isr_pct']:6.2f} {r['isr_cycles_per_step']:12.1f} "
          f"{r['jitter_p999_us']:8.3f}/{r['jitter_max_us']:8.3f} {r['packing_max_us']:11.3f} "
          f"{r['total_p999_us']:11.3f} {r['queue_bytes']:7} {r['min_buffer_us'] / 1000:10.2f}  "
          f"{'PASS' if r['good'] else 'FAIL ' + r['result']}"
          + (f" ({r['steps']} steps, {r['edges']} edges)" if r["edges"] != r["steps"] else ""),
          flush=True)


def check(pico, _args):
    """Short sanity test before the long runs."""
    print(HEADER)
    bad = 0
    for name, moves, total in (("lines", [(16, 0, 16000)], 3000),
                               ("reversals", [(80, 0, 16000), (-80, 0, 16000)], 200),
                               ("circle", circle(10, 0.2, 100), 628)):
        print(name)
        pico.load(moves)
        pico.config()
        for mode in MODES:
            r = pico.run(mode, total, 0.3)
            show(r, 2)
            bad += not r["good"]
    sys.exit(1 if bad else 0)


def real(pico, args):
    rows = []
    for name, moves in workloads(args.gcode).items():
        pico.load(moves)
        pico.config()
        # Repeat the moves until the job lasts about 2.5 s. Ask the planner how
        # long it takes, as corners can make it much slower than the set speed.
        total = max(len(moves), 300)
        seconds = pico.run("A", total, 0.001)["planned_s"]
        total = max(1, round(total * 2.5 / seconds)) if seconds < 2.5 else total
        planned = pico.run("A", total, 0.001)["planned_s"]
        print(f"\n{name} ({len(moves)} moves loaded, {total} run)\n{HEADER}")
        for tolerance in (2, 25):
            pico.config(tolerance=tolerance)
            for mode in MODES:
                cost = pico.ask(f"plan {mode} {total}", "plan", timeout=60)
                for repeat in range(1, 4 if tolerance == 2 else 2):
                    # Measure the CPU for most of the job, not just the start.
                    r = pico.run(mode, total, max(0.5, 0.75 * planned))
                    r["plan_cycles_per_move"] = round(cost["look_ahead"] / total)
                    r["step_time_cycles_per_step"] = round(
                        (cost["with_step_times"] - cost["look_ahead"]) / max(1, r["steps"]), 1)
                    r["pack_cycles_per_move"] = round((cost["with_packing"] - cost["look_ahead"]) / total)
                    r["delay_cycles_per_step"] = round(
                        (cost["with_delays"] - cost["with_packing"]) / max(1, r["steps"]), 2)
                    r["planning_pct"] = round(100 * cost["with_delays"] / CLOCK / r["planned_s"], 3)
                    rows.append(dict(job=name, tolerance_us=tolerance, repeat=repeat, **r))
                    show(r, tolerance)
                print(f"       planning alone: {r['plan_cycles_per_move']:,} cycles/move look-ahead, "
                      f"{r['pack_cycles_per_move']:,} packing (includes finding the step times it uses), "
                      f"{r['step_time_cycles_per_step']} per step if every step time is found, "
                      f"{r['delay_cycles_per_step']} per step "
                      f"for delays = {r['planning_pct']:.2f}% CPU", flush=True)
        save("abcd_real.csv", rows)


def limits(pico, _args):
    """The fastest speed each can run, up to 150,000 steps/s, for each line length."""
    rows = []
    # Very high acceleration, so the run is nearly all at the target speed.
    pico.config(accel=2e7, corner=CORNER)

    def attempt(mode, length, speed, seconds, phase):
        pico.load([(length, 0, speed)])
        total = max(1, round(speed * seconds / length))
        r = pico.run(mode, total, 0.05)
        # If the look-ahead window is too short to reach the speed, it's not a limit.
        r["reached"] = r["steps_per_s"] > 0.95 * speed
        rows.append(dict(phase=phase, steps_per_move=length, target_steps_s=round(speed), **r))
        load = "invalid" if r["cpu_load_pct"] is None else f"{r['cpu_load_pct']:.1f}"
        print(f"   {mode} {length:3} steps/move, {speed:9,.0f} steps/s = {speed / length:9,.0f} moves/s, "
              f"load {load:>7}%, late {r['max_late_us']:.2f} us, min buffer "
              f"{r['min_buffer_us'] / 1000:6.2f} ms, jitter p99.9 {r['jitter_p999_us']:.3f} us  "
              f"{'PASS' if r['good'] else 'FAIL ' + r['result']}"
              f"{'' if r['reached'] else ' (speed not reached)'}", flush=True)
        return r["good"]

    for length in (80, 40, 16, 8, 1):
        for mode in "ABC":
            low, high = None, None
            top = 150000
            for speed in (2000, 10000, 20000, 40000, 60000, 80000, 100000, 125000, top):
                if attempt(mode, length, speed, 1.5, "search"):
                    low = speed
                else:
                    high = speed
                    break
            while low and high and high / low > 1.04:
                middle = round((low + high) / 2)
                if attempt(mode, length, middle, 1.5, "search"):
                    low = middle
                else:
                    high = middle
            # The result must pass three longer runs. Step down 5% after a failure.
            while low and low > 1000:
                if all(attempt(mode, length, low, 3, "confirm") for _ in range(3)):
                    break
                low = round(low * 0.95)
            print(f"--> {mode}, {length} steps/move: {low or 0:,} steps/s, "
                  f"{(low or 0) / length:,.0f} moves/s{' (top of test)' if low == top else ''}",
                  flush=True)
        save("abc_limits.csv", rows)


def fast_run(pico, mode, length, period, words, seconds, tolerance=2, most=65535, half_gap=0):
    """One run with short pulses. length is steps per move, or 0 for one long move."""
    speed = CLOCK / period
    high = max(2, min(450, period // 4))
    # The hardware minimum, plus a cycle of room for rounding in B and C.
    shortest = high + 3 + (mode.rstrip("+") != "A")
    if period < shortest:
        return None
    pico.ask(f"setup {high} {max(shortest, min(900, period * 3 // 4))} {most} {half_gap} {words}", "ok")
    if length:
        # Enough to reach full speed (and stop) well inside the look-ahead window.
        pico.config(accel=max(2e7, speed * speed / (length * 150)), tolerance=tolerance)
        pico.load([(length, 0, speed)])
        r = pico.run(mode, max(1, round(speed * seconds / length)), 0.05)
    else:
        # Reach full speed in 20 ms. The CPU loop starts after 50 ms.
        pico.config(accel=speed * 50, tolerance=tolerance)
        pico.load([(round(speed * seconds), 0, speed)])
        r = pico.run(mode, 1, 0.05)
    # The right number of steps is not enough: they must also finish on time and
    # stay within the timing limit. Detecting the end can take about 2 ms.
    extra = r["elapsed_s"] - r["planned_s"]
    r["extra_ms"] = round(extra * 1000, 3)
    r["measured_steps_s"] = round(r["edges"] / r["elapsed_s"])
    r["reached"] = length == 0 or r["steps_per_s"] > 0.95 * speed
    r["good"] = (r["good"] and r["reached"] and -0.001 <= extra <= 0.003
                 and r["delayed_steps"] <= 0.0001 * r["steps"])
    r["late_over_one_step"] = r["max_late_us"] > period / 150
    # The capture program needs several cycles per edge.
    r["jitter_valid"] = period >= 20
    load = "n/a" if r["cpu_load_pct"] is None else f"{r['cpu_load_pct']:.1f}%"
    jitter = f"{r['jitter_p999_us']:.3f}/{r['jitter_max_us']:.3f}" if r["jitter_valid"] else "n/a"
    name = f"{length:2} steps/move" if length else "one long move"
    print(f"  {mode} {name} {words * 4 // 1024:2} KB {period:5} cycles {speed:12,.0f} steps/s  "
          f"load {load:>6}  refill {r['refill_pct']:5.1f}%  isr {r['isr_pct']:5.1f}%  "
          f"late {r['max_late_us']:5.2f} us  jitter {jitter:>13}  queue {r['queue_bytes']:5} B  "
          f"{'PASS' if r['good'] else 'FAIL ' + r['result']} (end {r['extra_ms']:+.2f} ms, "
          f"{r['delayed_steps']} delayed{'' if r['reached'] else ', speed not reached'})"
          + (f" ({r['steps']} steps, {r['edges']} edges)" if r["edges"] != r["steps"] else ""),
          flush=True)
    return dict(steps_per_move=length, period_cycles=period, target_steps_s=round(speed),
                pulse_high_cycles=high, queue_kb=words * 4 // 1024, **r)


def find_fastest(pico, rows, mode, length, words, periods, confirm_seconds, **options):
    def attempt(period, seconds, phase):
        r = fast_run(pico, mode, length, period, words, seconds, **options)
        if r:
            rows.append(dict(phase=phase, **options, **r))
        return bool(r and r["good"])

    good = bad = None  # periods: smaller is faster
    for period in periods:
        if attempt(period, 1, "search"):
            good = period
        else:
            bad = period
            break
    while good and bad and good - bad > max(1, bad // 50):
        middle = (good + bad) // 2
        if attempt(middle, 1, "search"):
            good = middle
        else:
            bad = middle
    # The result must pass three longer runs. Slow down after a failure.
    while good and good < 20000:
        if all(attempt(good, confirm_seconds, "confirm") for _ in range(3)):
            break
        good += max(1, good // 30)
    name = f"{length} steps per move" if length else "one long move"
    moves = f", {CLOCK / good / length:,.0f} moves/s" if good and length else ""
    print(f"--> {mode}, {name}, {words * 4 // 1024} KB queue: "
          + (f"{good} cycles per step = {CLOCK / good:,.0f} steps/s{moves}" if good else "none passed"),
          flush=True)


FAST_PERIODS = (1000, 500, 300, 200, 150, 120, 100, 75, 60, 50, 40, 36, 30, 25, 20, 15, 12,
                10, 8, 7, 6, 5)


def single(pico, _args):
    """Fastest rate for one long move, so short-move planning is not the limit."""
    rows = []
    try:
        for mode, words in (("A", 4096), ("B", 4096), ("C", 4096), ("C", 16384)):
            find_fastest(pico, rows, mode, 0, words, FAST_PERIODS, 4)
            save("abc_single.csv", rows)
    finally:
        pico.ask("setup 450 900 512 1 4096", "ok")


def short(pico, _args):
    """Fastest rate for straight lines made of short moves, with no 150k limit.

    Same limits for all: Klipper's 25 us and half a step gap, up to 1,024 steps
    per packet."""
    rows = []
    try:
        for length in (80, 40, 16, 8, 1):
            for mode in MODES:
                # Start slow enough that the first speed always passes.
                slow = {1: (15000, 10000, 7000, 5000, 4000, 3000, 2000),
                        8: (3000, 2000, 1500, 1200)}.get(length, ())
                find_fastest(pico, rows, mode, length, 4096, slow + FAST_PERIODS, 3,
                             tolerance=25, most=1024, half_gap=1)
            save("abcd_short_limits.csv", rows)
    finally:
        pico.ask("setup 450 900 512 1 4096", "ok")


def steponly(pico, _args):
    """B and D's step interrupts alone. As in Klipper's benchmark, every packet
    (60,000 steps, add = 0) is queued first, and nothing is planned while it runs."""
    rows = []

    def attempt(mode, period, seconds, phase):
        high = max(2, min(450, period // 4))
        pico.ask(f"setup {high} {max(high + 4, min(899, period * 3 // 4))} 65535 0 4096", "ok")
        packets = max(1, min(256, round(seconds * CLOCK / period / 60000)))
        r = pico.ask(f"steponly {mode} {period} {packets}", "step_only", timeout=60)
        extra = (r["elapsed_s"] - r["planned_s"]) * 1000
        good = r["result"] == "complete" and r["edges"] == r["steps"] and abs(extra) < 1
        rows.append(dict(phase=phase, extra_ms=round(extra, 4), good=good, **r))
        late = f", late {r['max_late_us']:.2f} us" if r["max_late_us"] >= 0 else ""
        print(f"  {mode} {period:4} cycles {CLOCK / period:10,.0f} steps/s  {r['edges']:,} of "
              f"{r['steps']:,} edges, end {extra:+.4f} ms{late}  "
              f"{'PASS' if good else 'FAIL ' + r['result']}", flush=True)
        return good

    try:
        for mode in ("B", "D"):
            good = bad = None
            for period in (300, 250, 200, 150, 120, 100, 90, 80, 70, 60, 50, 45, 40, 36, 32,
                           28, 24, 20):
                if attempt(mode, period, 1, "search"):
                    good = period
                else:
                    bad = period
                    break
            while good and bad and good - bad > 1:
                middle = (good + bad) // 2
                if attempt(mode, middle, 1, "search"):
                    good = middle
                else:
                    bad = middle
            while good and good < 300:
                if all(attempt(mode, good, 4, "confirm") for _ in range(3)):
                    break
                good += 1
            print(f"--> {mode} steps only: {good} cycles = {CLOCK / good:,.0f} steps/s"
                  if good else f"--> {mode}: none passed", flush=True)
        save("abcd_step_only.csv", rows)
    finally:
        pico.ask("setup 450 900 512 1 4096", "ok")


def gcode_run(pico, mode, moves, base_s, scale, seconds):
    """Runs the same path `scale` times faster: speed and corner speed times `scale`,
    and acceleration times its square. base_s is how long the moves take at 1x."""
    period = CLOCK / (max(m[2] for m in moves) * scale)  # cycles per step, going straight along X
    high = int(max(2, min(450, period // 4)))
    pico.ask(f"setup {high} {int(max(high + 4, min(900, period * 3 // 4)))} 1024 1 4096", "ok")
    pico.config(accel=ACCEL * scale ** 2, corner=CORNER * scale, tolerance=QUICK_US)
    pico.load([(x, y, speed * scale) for x, y, speed in moves])
    r = pico.run(mode, max(1, round(len(moves) * seconds * scale / base_s)), 0.05)
    # It can end before the planned time if the last moves don't move X.
    extra = r["elapsed_s"] - r["planned_s"]
    r["extra_ms"] = round(extra * 1000, 3)
    r["good"] = (r["good"] and -0.02 <= extra <= 0.003
                 and r["delayed_steps"] <= 0.0001 * r["steps"])
    print(f"  {mode:>3} {scale:7.1f}x {r['moves_per_s']:9,.0f} moves/s {r['steps_per_s']:9,.0f} steps/s  "
          f"min buffer {r['min_buffer_us'] / 1000:6.2f} ms, worst error {r['packing_max_us']:5.2f} us  "
          f"{'PASS' if r['good'] else 'FAIL ' + r['result']} (end {r['extra_ms']:+.2f} ms, "
          f"{r['delayed_steps']} delayed)", flush=True)
    return dict(scale=scale, **r)


def gcode_top_speed(pico, rows, modes, moves):
    print("G-CODE TOP SPEED (the same path, run faster)")
    pico.ask("setup 450 900 1024 1 4096", "ok")
    pico.config(tolerance=QUICK_US)
    pico.load(moves)
    base_s = pico.run("A", len(moves), 0.001)["planned_s"]
    for mode in modes:
        def attempt(scale, seconds, phase):
            r = gcode_run(pico, mode, moves, base_s, scale, seconds)
            rows.append(dict(test="gcode_top_speed", phase=phase, tolerance=QUICK_US, **r))
            return r["good"]

        good = bad = None
        scale = 40.0
        for _ in range(16):
            if attempt(scale, 0.5, "search"):
                good = scale
                if bad:
                    break
                scale *= 1.25
            else:
                bad = scale
                if good:
                    break
                scale /= 1.25
        while good and bad and bad / good > 1.04:
            middle = math.sqrt(good * bad)
            if attempt(middle, 0.5, "search"):
                good = middle
            else:
                bad = middle
        for _ in range(8):
            if not good or all(attempt(good, 1.5, "confirm") for _ in range(2)):
                break
            good /= 1.04
        else:
            good = None
        print(f"--> {mode}, G-code: " + (f"{good:.1f}x = {len(moves) * good / base_s:,.0f} moves/s"
              f"{'' if bad else ' (top of search)'}" if good else "none passed"), flush=True)


QUICK_MODES = "A,A2,A+,A2+"
QUICK_US = 10


def quick(pico, args):
    """One run per job, then a short search for each top speed. It starts from the
    measured planning cost. Top speeds are found to within about 4% and get two
    1.5 s confirming runs, so they are less certain than the longer tests."""
    started = time.monotonic()
    rows = []
    modes = args.modes.split(",")
    print(f"REALISTIC MOVES, {QUICK_US} us limit, one run each. Core 0's load for A+ and A2+ "
          "is look-ahead only, worked out from its planning cost")
    print(f"{'job':30} {'':>3} {'core 0 %':>8} {'core 1 %':>8} {'packets/s':>9} {'look-ahead':>10} {'packing':>8} "
          f"{'worst error us':>14} {'jitter us':>9} {'queue B':>7}")
    pico.ask("setup 450 900 1024 1 4096", "ok")
    pico.config(tolerance=QUICK_US)
    for name, moves in workloads(args.gcode).items():
        moves = moves[:1000]  # enough of the G-code to be useful
        pico.load(moves)
        total = max(len(moves), 300)
        seconds = pico.run("A", total, 0.001)["planned_s"]
        total = max(1, round(total * 1.5 / seconds))
        for mode in modes:
            c = pico.ask(f"plan {mode.rstrip('+')} {total}", "plan", timeout=60)
            r = pico.run(mode, total, 1.0)
            r["look_cycles_per_move"] = round(c["look_ahead"] / total)
            r["pack_cycles_per_move"] = round((c["with_packing"] - c["look_ahead"]) / total)
            if mode.endswith("+"):
                # Core 0 can plan up to 512 spans before the CPU is measured, which is
                # most of a short job. So use the full cost of look-ahead instead.
                r["core0_measured_pct"] = r["cpu_load_pct"]
                r["cpu_load_pct"] = round(100 * c["look_ahead"] / CLOCK / r["planned_s"], 3)
            rows.append(dict(test="job", job=name, tolerance_us=QUICK_US, **r))
            load, load1 = ("n/a" if v is None else f"{v:.2f}"
                           for v in (r["cpu_load_pct"], r["cpu1_load_pct"]))
            print(f"{name[:30]:30} {mode:>3} {load:>8} {load1:>8} {r['packets_per_s']:9,.0f} "
                  f"{r['look_cycles_per_move']:10,} {r['pack_cycles_per_move']:8,} "
                  f"{r['total_max_us']:14.2f} {r['jitter_max_us']:9.3f} {r['queue_bytes']:7}  "
                  f"{'PASS' if r['good'] else 'FAIL ' + r['result']}", flush=True)

    print("TOP SPEED (0 = one long move)")
    try:
        for length in (0, 80, 16, 8, 1):
            for mode in modes:
                # Same limits for all, except that half a gap is off for one long move:
                # at 6 cycles per step it is smaller than A's 4-cycle packet overhead.
                options = (dict(tolerance=QUICK_US, most=65535, half_gap=0) if length == 0 else
                           dict(tolerance=QUICK_US, most=1024, half_gap=1))
                if length:
                    # Guess the period that would just use up the whole core.
                    pico.ask("setup 450 900 1024 1 4096", "ok")
                    pico.config(accel=2e7, tolerance=QUICK_US)
                    pico.load([(length, 0, 16000)])
                    c = pico.ask(f"plan {mode.rstrip('+')} 3000", "plan", timeout=60)
                    work = c["with_packing"]
                    if mode.endswith("+"):  # the busier core sets the limit
                        work = max(c["look_ahead"], work - c["look_ahead"])
                    guess = work / 3000 / length + (100 if mode == "D" else 0)
                else:
                    guess = 400 if mode == "D" else 8

                def attempt(period, seconds, phase):
                    r = fast_run(pico, mode, length, period, 4096, seconds, **options)
                    if r:
                        rows.append(dict(test="top_speed", phase=phase, **options, **r))
                    return bool(r and r["good"])

                good = bad = None
                period = max(5, round(guess * 1.1))
                for _ in range(14):
                    if attempt(period, 0.5, "search"):
                        good = period
                        if bad or period <= 5:
                            break
                        period = max(5, min(period - 1, round(period / 1.2)))
                    else:
                        bad = period
                        if good:
                            break
                        period = max(period + 1, round(period * 1.2))
                while good and bad and good - bad > max(1, good // 25):
                    middle = (good + bad) // 2
                    if attempt(middle, 0.5, "search"):
                        good = middle
                    else:
                        bad = middle
                for _ in range(8):
                    if not good or all(attempt(good, 1.5, "confirm") for _ in range(2)):
                        break
                    good += max(1, good // 25)
                else:
                    good = None
                name = f"{length} steps/move" if length else "one long move"
                moves = f" = {CLOCK / good / length:,.0f} moves/s" if good and length else ""
                print(f"--> {mode}, {name}: "
                      + (f"{CLOCK / good:,.0f} steps/s ({good} cycles){moves}" if good
                         else "none passed"), flush=True)
        if args.gcode:
            gcode_top_speed(pico, rows, modes, read_gcode(args.gcode, 100))
    finally:
        pico.ask("setup 450 900 512 1 4096", "ok")
        save(args.out, rows)
    print(f"Took {(time.monotonic() - started) / 60:.1f} minutes")


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("test", choices=("quick", "check", "real", "limits", "single", "short", "steponly"))
    parser.add_argument("--step-wire-unplugged", action="store_true")
    parser.add_argument("--modes", default=QUICK_MODES, help="for quick, e.g. A,A2,A2+,D")
    parser.add_argument("--out", default="quick.csv", help="results file for the quick test")
    parser.add_argument("--gcode", type=Path, help="G-code file for the real test")
    args = parser.parse_args()
    if args.test in ("quick", "single", "short", "steponly") and not args.step_wire_unplugged:
        sys.exit("Turn motor power off, unplug the STEP wire from the Pico, then add "
                 "--step-wire-unplugged")
    unknown = set(args.modes.split(",")) - {*MODES, "A+", "A2+"}
    if unknown:
        sys.exit(f"unknown modes: {', '.join(sorted(unknown))}")
    pico = Pico()
    pico.calibrate()
    {"quick": quick, "check": check, "real": real, "limits": limits, "single": single,
     "short": short, "steponly": steponly}[args.test](pico, args)


if __name__ == "__main__":
    main()
