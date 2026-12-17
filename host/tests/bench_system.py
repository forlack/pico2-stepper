#!/usr/bin/env python3
"""CPU load, batch rate and 50M pulse benchmarks. The driver stays disabled.

TURN MOTOR POWER OFF AND UNPLUG THE STEP WIRE FIRST.
Usage: bench_system.py --step-wire-unplugged [cpu] [batches] [fast]   (default: all)

CPU load = 1 - idle loop time / loop time with motion. The loop runs from RAM on
core 0, the core that does all the motion work. The idle loop is timed with the
refill timer off. USB stays on for both, with no commands sent during a loop.
"""
import csv
import statistics
import sys
import time
from pathlib import Path

from hardware_test import Pico, find_port

CLOCK = 150_000_000
OUTPUT = Path(__file__).resolve().parents[2] / "boards" / "pico" / "benchmarks"


class Bench:
    def __init__(self):
        self.pico = Pico(find_port())
        status = self.pico.ok("status")
        if status["moving"] or status["enabled"]:
            sys.exit("The motor is moving or the driver is enabled. Stop and disable it first.")
        self.saved = self.pico.ok("params")

    def ask(self, command, kind, timeout=30):
        self.pico.s.write((command + "\n").encode())
        reply = self.pico.wait_for(kind, "error", "finished", timeout=timeout)
        if reply["type"] == "finished":  # the move ended early: keep it for run()
            self.finished = reply
            reply = self.pico.wait_for(kind, "error", timeout=timeout)
        assert reply["type"] == kind, (command, reply)
        return reply

    def spin(self, iterations, idle=False):
        return self.ask(f"spin {iterations}{' idle' if idle else ''}", "spin")

    def set(self, **values):
        for name, value in values.items():
            self.pico.ok(f"set {name} {value}")

    def calibrate(self):
        """Time the loop with nothing running: first rough, then 5 one-second runs."""
        rough = self.spin(5_000_000, idle=True)
        self.per_second = round(5_000_000 * 1e6 / rough["elapsed_us"])
        times = [self.spin(self.per_second, idle=True)["elapsed_us"] for _ in range(5)]
        self.idle = statistics.median(times) / self.per_second  # us per iteration
        spread = 100 * (max(times) - min(times)) / statistics.median(times)
        return times, spread

    def run(self, command, seconds, spin_seconds, settle=0.1):
        """Run one move, measuring CPU load while it is moving."""
        self.finished = None
        self.pico.ok(command)
        time.sleep(settle)
        spin = self.spin(round(self.per_second * spin_seconds))
        f = self.finished or self.pico.wait_for("finished", timeout=seconds + 10)
        p = self.ask("profile", "profile")
        extra = f["elapsed_us"] - f["planned_us"]
        # If motion ended during the loop, its load means nothing.
        valid = spin["moving_start"] and spin["moving_end"]
        load = 100 * (1 - self.idle * spin["iterations"] / spin["elapsed_us"]) if valid else None
        inside = 100 * (p["tick"]["total"] + p["dma"]["total"]) / (f["elapsed_us"] * CLOCK / 1e6)
        return dict(
            result=f["result"], steps=f["planned_steps"], edges=f["emitted_steps"],
            planned_us=f["planned_us"], elapsed_us=f["elapsed_us"], extra_us=extra,
            # Finish detection can add about 2 ms.
            timing_ok=-100 <= extra <= 2500,
            cpu_load_pct=None if load is None else round(load, 3),
            handlers_only_pct=round(inside, 3), batches=p["plan"]["count"],
            batches_per_s=round(p["plan"]["count"] / f["elapsed_us"] * 1e6),
            plan_avg_cycles=round(p["plan"]["total"] / max(1, p["plan"]["count"])),
            plan_max_cycles=p["plan"]["max"],
            tick_avg_cycles=round(p["tick"]["total"] / max(1, p["tick"]["count"])),
            tick_max_cycles=p["tick"]["max"], dma_irqs=p["dma"]["count"],
            dma_avg_cycles=round(p["dma"]["total"] / max(1, p["dma"]["count"])),
            dma_max_cycles=p["dma"]["max"])

    def cpu(self):
        rows = []
        times, spread = self.calibrate()
        print(f"\nCPU LOAD. Idle loop times: {times} us (spread {spread:.4f}%)")
        timer = [self.spin(self.per_second)["elapsed_us"] for _ in range(3)]
        base = 100 * (1 - self.idle * self.per_second / statistics.median(timer))
        print(f"Refill timer on, not moving: {base:.3f}%")
        rows.append(dict(test="timer_only", cpu_load_pct=round(base, 3)))
        print(f"{'test':>12} {'steps/s':>11} {'batch us':>8} {'run':>3} {'load %':>8} {'handlers %':>10} "
              f"{'batches/s':>9} {'plan avg/max':>13} {'DMA avg':>7}  result")

        def record(test, rate, batch_us, repeat, r, **extra):
            rows.append(dict(test=test, speed_steps_s=round(rate), batch_us=batch_us,
                             repeat=repeat, **extra, **r))
            good = r["result"] == "complete" and r["edges"] == r["steps"] and r["timing_ok"]
            load = "invalid" if r["cpu_load_pct"] is None else f"{r['cpu_load_pct']:.3f}"
            print(f"{test:>12} {rate:11,.0f} {batch_us:8} {repeat:3} {load:>8} "
                  f"{r['handlers_only_pct']:10.3f} {r['batches_per_s']:9,} "
                  f"{r['plan_avg_cycles']:6}/{r['plan_max_cycles']:6} {r['dma_avg_cycles']:7}  "
                  f"{'PASS' if good else 'FAIL ' + r['result']}", flush=True)

        for period in (1000, 150, 5):
            for batch_us in (500, 2000, 20000):
                self.set(batch_us=batch_us)
                for repeat in (1, 2, 3):
                    r = self.run(f"bench {period} {round(CLOCK / period * 1.6)}", 1.6, 1.0)
                    record("constant", CLOCK / period, batch_us, repeat, r)
        # Real ramps at 1,500 RPM and 2,400 RPM/s, at 1/4 and 1/16. The loop starts
        # with the move and ends inside its 0.62 s acceleration.
        for speed, accel, steps in ((20000, 32000, 25000), (80000, 128000, 100000)):
            for batch_us in (500, 2000, 20000):
                self.set(speed=speed, accel=accel, start=80, batch_us=batch_us)
                for repeat in (1, 2, 3):
                    r = self.run(f"move {steps}", 3, 0.5, settle=0)
                    record("accelerating", speed, batch_us, repeat, r, accel=accel)
        after = self.spin(self.per_second, idle=True)["elapsed_us"]
        drift = 100 * (after / (self.idle * self.per_second) - 1)
        print(f"Idle loop after the tests: {after} us (drift {drift:+.4f}%)")
        rows.append(dict(test="idle_drift", cpu_load_pct=round(drift, 4)))
        self.save("pio_cpu.csv", rows)

    def batches(self):
        rows = []
        self.calibrate()
        print("\nBATCH RATE (constant speed)")
        print(f"{'steps/batch':>11} {'target/s':>9} {'batches/s':>9} {'load %':>8} {'plan avg/max':>13} "
              f"{'tick max':>8} {'extra us':>8}  result")

        def attempt(size, target, seconds=1.6, phase="search"):
            # A batch lasts size * period + 3 cycles.
            period = max(5, round((CLOCK / target - 3) / size))
            rate = CLOCK / (size * period + 3)
            self.set(batch_steps=size, batch_us=100000)  # so only batch_steps limits it
            r = self.run(f"bench {period} {size * round(rate * seconds)}", seconds,
                         0.25)  # short, so it can finish before the move at high load
            good = r["result"] == "complete" and r["edges"] == r["steps"] and r["timing_ok"]
            rows.append(dict(test=phase, steps_per_batch=size, period_cycles=period,
                             target_batches_s=round(rate), passed=good, **r))
            load = "invalid" if r["cpu_load_pct"] is None else f"{r['cpu_load_pct']:.2f}"
            print(f"{size:11} {rate:9,.0f} {r['batches_per_s']:9,} {load:>8} "
                  f"{r['plan_avg_cycles']:6}/{r['plan_max_cycles']:6} {r['tick_max_cycles']:8} "
                  f"{r['extra_us']:+8}  {'PASS' if good else 'FAIL ' + r['result']}", flush=True)
            return good

        best = {}
        for size in (1, 16):
            low = high = None
            for target in (2000, 5000, 10000, 20000, 30000, 40000, 50000, 60000, 80000,
                           100000, 120000, 140000, 170000, 200000):
                if attempt(size, target):
                    low = target
                else:
                    high = target
                    break
            while low and high and high / low > 1.02:
                middle = (low + high) / 2
                if attempt(size, middle):
                    low = middle
                else:
                    high = middle
            # The result must pass three longer runs. Step down 5% after a failure.
            while low and low > 1000:
                if all(attempt(size, low, 5, "confirm") for _ in range(3)):
                    break
                low *= 0.95
            best[size] = low
            print(f"--> {size} step(s) per batch: {low:,.0f} batches/s passed 3 runs of 5 s")

        # Real speed changes: every step has its own newly planned timing.
        print("One step per batch while accelerating to part of that rate in 1 s:")
        for part in (0.5, 0.75, 0.9, 1.0):
            speed = min(150000, round((best[1] or 0) * part))
            self.set(speed=speed, accel=speed, start=80, batch_steps=1, batch_us=2000)
            r = self.run(f"move {round(speed * 1.2)}", 5, 0.25, settle=0)
            good = r["result"] == "complete" and r["edges"] == r["steps"] and r["timing_ok"]
            rows.append(dict(test="ramp", steps_per_batch=1, target_batches_s=speed, passed=good, **r))
            print(f"{1:11} {speed:9,} {r['batches_per_s']:9,} {r['cpu_load_pct'] or 0:8.2f} "
                  f"{r['plan_avg_cycles']:6}/{r['plan_max_cycles']:6} {r['tick_max_cycles']:8} "
                  f"{r['extra_us']:+8}  {'PASS' if good else 'FAIL ' + r['result']}", flush=True)
        self.save("pio_batches.csv", rows)

    def fast(self):
        rows = []
        print("\nABOVE 30M (3-cycle test program). Timing checks the sender. Edges check the pin, "
              "as the counter reads it.")
        print(f"{'pad':>8} {'cycles':>6} {'target/s':>12} {'measured/s':>12} {'edge diff':>12} "
              f"{'extra us':>8}  timing  edges")
        self.set(batch_us=2000)

        def attempt(mode, period, seconds):
            steps = round(CLOCK / period * seconds)
            self.pico.ok(f"bench {period} {steps} {mode}")
            f = self.pico.wait_for("finished", timeout=seconds + 10)
            extra = f["elapsed_us"] - f["planned_us"]
            # A wrong edge count reports count_mismatch, but its time is still valid.
            timing = f["result"] in ("complete", "count_mismatch") and -100 <= extra <= 2500
            edges = f["emitted_steps"] == steps
            measured = f["emitted_steps"] / f["elapsed_us"] * 1e6
            rows.append(dict(mode=mode, period_cycles=period, target_steps_s=round(CLOCK / period),
                             counted_steps_s=round(measured), steps=steps,
                             edges=f["emitted_steps"], planned_us=f["planned_us"],
                             elapsed_us=f["elapsed_us"], result=f["result"],
                             timing_passed=timing, edges_passed=edges))
            print(f"{mode:>8} {period:6} {CLOCK / period:12,.0f} {measured:12,.0f} "
                  f"{f['emitted_steps'] - steps:+12,} {extra:+8}  {'PASS' if timing else 'FAIL':6}  "
                  f"{'PASS' if edges else 'FAIL'}", flush=True)
            return timing and edges

        for mode in ("fast", "fastpad"):
            for period in (5, 4, 3):
                attempt(mode, period, 2)
            for _ in range(3):
                attempt(mode, 3, 5)
        self.save("pio_fast.csv", rows)

    def check_normal(self):
        self.set(batch_steps=0, batch_us=2000, speed=150000)
        self.pico.ok("move_const 150000")
        f = self.pico.wait_for("finished", timeout=5)
        assert f["result"] == "complete" and f["emitted_steps"] == 150000, f
        assert abs(f["planned_us"] - 1_000_000) < 100, f
        assert -100 <= f["elapsed_us"] - f["planned_us"] <= 2500, f
        print("Normal move after the benchmark: OK")

    def restore(self):
        self.pico.send("abort")
        self.pico.send("dry off")
        for name in ("speed", "accel", "start", "batch_us", "queue_us"):
            self.pico.send(f"set {name} {self.saved[name]}")
        self.pico.send("set batch_steps 0")

    def save(self, name, rows):
        OUTPUT.mkdir(exist_ok=True)
        fields = list(dict.fromkeys(key for row in rows for key in row))
        with (OUTPUT / name).open("w", newline="") as file:
            writer = csv.DictWriter(file, fields)
            writer.writeheader()
            writer.writerows(rows)
        print("Saved", OUTPUT / name)


def main():
    if "--step-wire-unplugged" not in sys.argv[1:]:
        sys.exit("Turn motor power off, unplug the STEP wire from the Pico, then add "
                 "--step-wire-unplugged")
    tests = [a for a in sys.argv[1:] if not a.startswith("--")] or ["cpu", "batches", "fast"]
    if set(tests) - {"cpu", "batches", "fast"}:
        sys.exit(__doc__)
    bench = Bench()
    try:
        bench.pico.ok("dry on")
        bench.set(queue_us=20000, batch_steps=0)
        for name in tests:
            getattr(bench, name)()
            bench.set(batch_steps=0)
        bench.check_normal()
    finally:
        bench.restore()


if __name__ == "__main__":
    main()
