#!/usr/bin/env python3
"""Four axes at once: one core, fixed cores, or jobs shared between cores (dynamic).

Needs the separate firmware: ./build.sh flash. It holds EN off, can't turn the driver
on, and never uses the driver's STEP and DIR pins. It pulses GP6 to GP13, so nothing
may be connected to those.

Usage: bench_multi.py check    a quick run of each mode, with every check
       bench_multi.py plan     planning only, with no pulses
       bench_multi.py speed    the main test: real pulses, top moves/s and CPU load
       bench_multi.py stops    Stop, and one axis running out of steps
       bench_multi.py all      all of them
       Add --gcode FILE to run plan and speed on that file's X and Y lines instead, with
       an E axis that follows them.
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

import serial
from serial.tools import list_ports

CLOCK = 150e6
MODES = ("one", "fixed", "dynamic")
OUTPUT = Path(__file__).resolve().parent.parent / "benchmarks"
BASE_RATE = 1000      # moves/s at 1x
ACCEL, CORNER = 240000, 400
LIMIT_US = 10
COMPARE_RATE = 8000   # moves/s, for comparing CPU load


def circle(n, radius, *shares):
    """n short moves around a circle. Each share is (size, phase in degrees, amount per move)."""
    points = [[radius * size * math.cos(2 * math.pi * k / n + math.radians(phase)) + extra * k
               for size, phase, extra in shares] for k in range(n + 1)]
    moves = [[b - a for a, b in zip(p, q)] for p, q in zip(points, points[1:])]
    return [m + [math.sqrt(sum(v * v for v in m)) * BASE_RATE] for m in moves]


# Moves are 2 to 4 microsteps long, so a step rate limit isn't reached first.
N, R = 1000, 320
JOBS = {
    "equal": circle(N, R, (1, 0, 0), (1, 45, 0), (1, 90, 0), (1, 135, 0)),
    "one busy axis (X)": circle(N, R, (1, 0, 0), (0.02, 0, 0), (0, 0, 0), (0, 0, 0.05)),
    "print (X and Y, some E)": circle(N, R, (1, 0, 0), (1, 90, 0), (0, 0, 0), (0, 0, 0.1)),
    "two busy on one fixed core (X and Z)": circle(N, R, (1, 0, 0), (0, 0, 0), (1, 90, 0), (0, 0, 0)),
}


GCODE = "G-code (X and Y, with E following)"
NORMAL = (450, 900, 150000)  # pulse and shortest gap in cycles (3 and 6 us), top G-code speed
FAST = (75, 150, 900000)     # 0.5 and 1 us, so that pulses aren't the limit
LATE = 0.001                 # most steps that may be late to keep the shortest gap
base_rate = {}          # moves/s at 1x, if it isn't BASE_RATE


def use_gcode(pico, path):
    """Same settings as the one-motor benchmark: 100 mm/s, 3,000 mm/s^2 and 5 mm/s corners at 1x."""
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "abc"))
    from bench_abc import read_gcode
    moves = [[x, y, 0, 0.05 * math.hypot(x, y), speed] for x, y, speed in read_gcode(path, 100)[:2048]]
    JOBS.clear()
    JOBS[GCODE] = moves
    pico.load(GCODE, 1)
    r = pico.ask(f"run one {len(moves)}", "result", timeout=70)
    if found := problems(r):
        sys.exit(f"FAILED: {found}")
    base_rate[GCODE] = len(moves) / r["took_s"]
    lengths = sorted(math.hypot(m[0], m[1]) for m in moves)
    print(f"G-code: {len(moves)} moves, median {lengths[len(lengths) // 2]:.1f} microsteps, "
          f"{base_rate[GCODE]:.0f} moves/s at 1x", flush=True)


class Pico:
    def __init__(self):
        ports = [p.device for p in list_ports.comports() if p.vid == 0x2E8A]
        if len(ports) != 1:
            sys.exit(f"expected one Pico serial port, found {ports}")
        self.s = serial.Serial(ports[0], 115200, timeout=0.2, exclusive=True)
        time.sleep(0.3)
        self.s.reset_input_buffer()
        status = self.ask("status", "status")
        if status.get("firmware") != "multi_bench" or not status["driver_off"]:
            sys.exit("This is not the four-axis firmware with the driver off. Run ./build.sh flash")
        if not status["atomics_ok"]:
            sys.exit("Atomic operations don't work between cores, so claims aren't safe")
        self.loaded = None
        self.pulses = None
        self.set_pulses(NORMAL)
        print("Pico:", status, flush=True)
        print("Idle loop cycles:", self.ask("calibrate", "calibrate")["chunk_cycles"], flush=True)

    def ask(self, command, kind, timeout=10):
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

    def set_pulses(self, pulses):
        if self.pulses != pulses:
            self.ask(f"pulse {pulses[0]} {pulses[1]}", "ok")
            self.pulses, self.loaded = pulses, None

    def load(self, name, scale):
        """The same path, `scale` times faster."""
        if self.loaded == (name, scale):
            return
        self.ask("clear", "ok")
        moves = JOBS[name]
        for i in range(0, len(moves), 6):
            self.ask("m " + " ".join(f"{v:.7g}" for m in moves[i:i + 6]
                                     for v in m[:4] + [min(m[4] * scale, self.pulses[2]) if name == GCODE
                                                       else m[4] * scale]), "ok")
        self.ask(f"cfg {ACCEL * scale ** 2:.9g} {CORNER * scale:.9g} {LIMIT_US} 20000", "ok")
        self.loaded = (name, scale)

    def run(self, name, mode, scale, seconds, extra="", command="run"):
        self.load(name, scale)
        total = max(1, round(base_rate.get(name, BASE_RATE) * scale * seconds))
        r = self.ask(f"{command} {mode} {total} {extra}".strip(), "result", timeout=70)
        r["job"], r["scale"] = name, scale
        r["moves_per_s"] = total / r["took_s"] if r["took_s"] > 0 else 0
        return r


def problems(r):
    """Everything that isn't right about a complete run."""
    if r["result"] != "complete":
        return [f"{r['result']} on axis {r['ended_axis']} after {r['took_s'] * 1e3:.1f} ms"]
    found = []
    for i, a in enumerate(r["axes"]):
        if a["edges"] != a["steps"]:
            found.append(f"axis {i}: {a['edges']} pulses for {a['steps']} steps")
        if a["position"] != a["planned_position"]:
            found.append(f"axis {i}: sent to {a['position']}, planned {a['planned_position']}")
        if r["stopped_ms"] < 0:
            if not a["same_packets"]:
                found.append(f"axis {i}: packets differ from one core's")
            if a["compared"] != min(a["edges"], 4096):
                found.append(f"axis {i}: compared only {a['compared']} pulse times")
    if r["late"] > LATE * sum(a["edges"] for a in r["axes"]):
        found.append(f"{r['late']} late steps")
    if r["stopped_ms"] < 0 and (s := spread(r)) is not None and s > 10:
        found.append(f"pulse times differ from the plan, or between axes, by up to {s} cycles")
    return found


def spread(r):
    """Cycles between the earliest and latest pulse on any axis, compared with the plan."""
    used = [a for a in r["axes"] if a["compared"]]
    return max(a["latest"] for a in used) - min(a["earliest"] for a in used) if used else None


def show(r):
    c = r["cores"]
    print(f"  {r['mode']:>7} {r['moves_per_s']:8,.0f} moves/s  CPU {100 * c[0]['load']:5.1f}% + {100 * c[1]['load']:5.1f}%  "
          f"longest job {max(x['longest_job'] for x in c) / 150:6.1f} us  longest check "
          f"{max(x['longest_tick'] for x in c) / 150:7.1f} us  DMA interrupt {max(x['longest_isr'] for x in c) / 150:4.1f} us  "
          f"pulses {sum(a['edges'] for a in r['axes']):,} ({r['late']} delayed for the shortest gap)  "
          f"timing spread {spread(r)} cycles{'  LIMIT: ' + r['limit'] if 'limit' in r else ''}", flush=True)


def check(pico):
    print("\nQuick check at 2,000 moves/s: every pulse counted, and the last 4,096 per axis timed")
    results = []
    for name in JOBS:
        print(name)
        for mode in MODES:
            r = pico.run(name, mode, 2, 0.6)
            show(r)
            results.append(r)
            if found := problems(r):
                print(json.dumps(r))
                sys.exit(f"FAILED: {found}")
    return results


def plan(pico):
    print("\nPlanning only, no pulses. 40,000 moves, 3 runs each")
    results = []
    for name in JOBS:
        pico.load(name, 10)
        print(name)
        one = None
        hashes = None
        for mode in MODES:
            runs = [pico.ask(f"plan {mode} 40000", "plan", timeout=60) for _ in range(3)]
            for r in runs:
                found = [(a["hash"], a["packets"], a["steps"]) for a in r["axes"]]
                hashes = hashes or found
                if found != hashes:
                    sys.exit(f"FAILED: {mode} made different packets")
            r = sorted(runs, key=lambda x: x["cycles"])[1]
            r["job"] = name
            work = sum(c["job_cycles"] for c in r["cores"])
            rate = r["moves"] / (r["cycles"] / CLOCK)
            one = one or (rate, work)
            longest = max(c["longest_job"] for x in runs for c in x["cores"]) / 150
            results.append(r | {"moves_per_s": rate, "longest_job_us": longest, "work_cycles_per_move": work / r["moves"]})
            print(f"  {mode:>7} {rate:8,.0f} moves/s ({rate / one[0]:.2f}x)  work {work / r['moves']:6,.0f} cycles/move "
                  f"({100 * (work / one[1] - 1):+5.1f}%)  split {100 * r['cores'][0]['job_cycles'] / work:3.0f}% / "
                  f"{100 * r['cores'][1]['job_cycles'] / work:3.0f}%  longest job {longest:6.1f} us", flush=True)
    return results


def top_speed(pico, name, mode, start, pulses):
    """The fastest that works 3 times in a row for 2 seconds, and what stops it going faster."""
    pico.set_pulses(pulses)
    log = []
    limit = None

    def works(scale, seconds):
        nonlocal limit
        r = pico.run(name, mode, scale, seconds)
        found = problems(r)
        log.append(r | {"problems": found, "seconds": seconds, "pulses": pulses})
        if not found:
            return r
        # These two are the limits we're looking for. Anything else is a bug.
        if r["result"] == "underrun":
            limit = "ran out of steps"
        elif len(found) == 1 and found[0].endswith("late steps"):
            limit = "pulses too close"
        else:
            print(json.dumps(r))
            sys.exit(f"FAILED: {name}, {mode}, {scale:.2f}x: {found}")
        return None

    good, bad, scale = None, None, start
    for _ in range(20):
        if works(scale, 0.6):
            good = scale
            if bad:
                break
            scale *= 1.25
        else:
            bad = scale
            if good:
                break
            scale /= 1.25
    if not good or not bad:
        sys.exit(f"FAILED: no limit found for {name}, {mode}")
    while bad / good > 1.02:
        middle = math.sqrt(good * bad)
        if works(middle, 0.6):
            good = middle
        else:
            bad = middle
    while True:
        runs = []
        for _ in range(3):
            r = works(good, 2)
            if not r:
                break
            runs.append(r)
        if len(runs) == 3:
            return runs[-1] | {"limit": limit}, log
        good /= 1.02


def speed(pico):
    print(f"\nReal pulses on four axes, {LIMIT_US} us limit")
    results, logs = [], []
    for name in JOBS:
        print(f"{name}: at {COMPARE_RATE:,} moves/s")
        pico.set_pulses(NORMAL)
        for mode in MODES:
            r = pico.run(name, mode, COMPARE_RATE / base_rate.get(name, BASE_RATE), 2)
            if found := problems(r):
                sys.exit(f"FAILED: {found}")
            show(r)
            results.append(r | {"test": "compare"})
        for kind, pulses in (("fast", FAST), ("normal", NORMAL)):
            print(f"{name}: top speed with {kind} pulses ({pulses[0] / 150:g} us, at least {pulses[1] / 150:g} us apart)")
            for mode in MODES:
                r, log = top_speed(pico, name, mode, 12000 / base_rate.get(name, BASE_RATE), pulses)
                show(r)
                results.append(r | {"test": "top " + kind})
                logs += log
    return {"results": results, "searches": logs}


def stops(pico):
    print("\nStop, then one axis running out of steps, at 8,000 moves/s")
    results = []
    for name in ("equal", "print (X and Y, some E)"):
        for mode in MODES:
            delays, calls = [], []
            for at in range(5, 105, 7):
                r = pico.run(name, mode, 8, 0.5, str(at))
                results.append(r)
                if r["stopped_ms"] < 0 or (found := problems(r)):
                    print(json.dumps(r))
                    sys.exit(f"FAILED: Stop at {at} ms: {r['stopped_ms'] < 0 or found}")
                delays.append(r["brake_after_ms"])
                calls.append(r["stop_call_us"])
            print(f"  {name}, {mode}: {len(delays)} stops, pulses match positions on every axis. Braking starts "
                  f"after {min(delays):.1f} to {max(delays):.1f} ms, and Stop's planning takes up to {max(calls):.0f} us")
    for mode in MODES:
        for axis in range(4):
            r = pico.run("equal", mode, 8, 0.5, f"{axis} 100", command="starve")
            results.append(r)
            ok = r["result"] == "underrun" and r["ended_axis"] == axis and 0 <= r["stop_delay_us"] < 5
            last = [a["last_edge"] for a in r["axes"]]
            print(f"  {mode}: axis {axis} ran out {r['took_s'] * 1e3:.1f} ms in, and all four stopped "
                  f"{r['stop_delay_us']:.2f} us later. Last pulses within {(max(last) - min(last)) / 150:.0f} us of each other")
            if not ok:
                print(json.dumps(r))
                sys.exit("FAILED")
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("test", choices=["check", "plan", "speed", "stops", "all"])
    parser.add_argument("--gcode", type=Path)
    args = parser.parse_args()
    if args.gcode and args.test not in ("plan", "speed"):
        parser.error("--gcode only works with plan and speed")
    pico = Pico()
    if args.gcode:
        use_gcode(pico, args.gcode)
    tests = {"check": check, "plan": plan, "stops": stops, "speed": speed}
    results = {name: test(pico) for name, test in tests.items() if args.test in (name, "all")}
    OUTPUT.mkdir(exist_ok=True)
    path = OUTPUT / f"multi_{args.test}{'_gcode' if args.gcode else ''}.json"
    path.write_text(json.dumps(results))
    print(f"\nALL PASSED. Saved to {path.name}")


if __name__ == "__main__":
    main()
