#!/usr/bin/env python3
"""Find the highest step rate. Uses the full planner -> DMA -> PIO path at constant
speed, while a second PIO state machine counts rising edges on the real STEP pin.

TURN MOTOR POWER OFF AND UNPLUG THE STEP WIRE FIRST.
"""
import csv
import sys
from pathlib import Path

from hardware_test import Pico, find_port

CLOCK = 150_000_000
# Clock cycles per step. 36 is the same rate as Klipper's one-motor RP2350 result.
PERIODS = [1000, 300, 150, 75, 50, 36, 30, 20, 15, 12, 10, 9, 8, 7, 6, 5]
OUTPUT = Path(__file__).resolve().parents[2] / "boards" / "pico" / "benchmarks" / "pio_rate.csv"


def main():
    if "--step-wire-unplugged" not in sys.argv[1:]:
        sys.exit("Turn motor power off, unplug the STEP wire from the Pico, then add "
                 "--step-wire-unplugged")
    pico = Pico(find_port())
    status = pico.ok("status")
    if status["moving"] or status["enabled"]:
        sys.exit("The motor is moving or the driver is enabled. Stop and disable it first.")
    saved = pico.ok("params")
    rows = []

    def run(period, seconds, batch_us):
        pico.ok(f"set batch_us {batch_us}")
        target = CLOCK / period
        steps = round(target * seconds)
        pico.ok(f"bench {period} {steps}")
        f = pico.wait_for("finished", timeout=seconds + 5)
        extra = f["elapsed_us"] - f["planned_us"]
        # Finish detection can add about 2 ms. Anything else is a timing error.
        good = (f["result"] == "complete" and f["emitted_steps"] == steps
                and -100 <= extra <= 2500)
        measured = f["emitted_steps"] / f["elapsed_us"] * 1e6
        rows.append(dict(period_cycles=period, batch_us=batch_us, target_steps_s=round(target),
                         measured_steps_s=round(measured), steps_requested=steps,
                         edges_counted=f["emitted_steps"], planned_us=f["planned_us"],
                         elapsed_us=f["elapsed_us"], result=f["result"], passed=good))
        print(f"{period:6} {batch_us:8} {target:13,.0f} {measured:13,.0f} {steps:12,} "
              f"{f['emitted_steps'] - steps:+10,} {extra:+9} {f['result']:>15} "
              f"{'PASS' if good else 'FAIL'}", flush=True)

    print(f"{'cycles':>6} {'batch_us':>8} {'target/s':>13} {'measured/s':>13} {'steps':>12} "
          f"{'edge diff':>10} {'extra us':>9} {'result':>15}")
    pico.ok("dry on")
    try:
        for period in PERIODS:
            run(period, 2, 2000)
        passing = [r["period_cycles"] for r in rows if r["passed"]]
        if passing:
            best = min(passing)
            print(f"Repeating the fastest passing rate ({CLOCK / best:,.0f}/s):")
            for batch_us in (500, 2000, 20000):
                run(best, 10, batch_us)
        # Normal pulses must be back after the benchmark.
        pico.ok("set speed 150000")
        pico.ok("move_const 150000")
        f = pico.wait_for("finished", timeout=5)
        assert f["result"] == "complete" and f["emitted_steps"] == 150000, f
        assert abs(f["planned_us"] - 1_000_000) < 100, f
        assert -100 <= f["elapsed_us"] - f["planned_us"] <= 2500, f
        print("Normal move after the benchmark: OK")
    finally:
        pico.send("abort")
        pico.send("dry off")
        for name in ("speed", "batch_us"):
            pico.send(f"set {name} {saved[name]}")
        if rows:
            OUTPUT.parent.mkdir(exist_ok=True)
            with OUTPUT.open("w", newline="") as file:
                writer = csv.DictWriter(file, rows[0].keys())
                writer.writeheader()
                writer.writerows(rows)
            print("Saved", OUTPUT)


if __name__ == "__main__":
    main()
