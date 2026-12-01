#!/usr/bin/env python3
"""Runs the real dashboard with a real Pico, using test runs. The driver stays off, and
this blocks every command that could turn it on. Needs a display.

Usage: python3 tests/gcode_hardware_test.py [FILE.gcode] [--cores 2]
(the file runs as X only)
"""
import argparse
import json
import sys
import tempfile
import time
import tkinter as tk
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import dashboard
from dashboard_test import close, pump, set_text
from hardware_test import find_port

real_send = dashboard.Link.send


def safe_send(self, command, callback=None):
    assert command.split()[0] != "enable", "this test must never turn the driver on"
    return real_send(self, command, callback)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("file", nargs="?")
    parser.add_argument("--cores", choices=("1", "2"), default="1")
    args = parser.parse_args()
    dashboard.Link.send = safe_send
    folder = tempfile.TemporaryDirectory()
    dashboard.CONFIG = Path(folder.name) / "settings.json"  # not the real one
    dashboard.CONFIG.write_text(json.dumps({"microsteps": 16}))
    dashboard.messagebox.showwarning = lambda *args: sys.exit(f"warning: {args}")
    root = tk.Tk()
    app = dashboard.App(root, find_port())
    pump(root, lambda: app.status and app.vars["speed"].get())
    assert not app.status["enabled"] and not app.status["moving"], app.status
    app.send("dry off")
    app.zero_button.invoke()
    pump(root, lambda: app.status["position"] == 0 and not app.status["dry"])
    accel = app.vars["accel"].get()
    app.cores.set(args.cores)
    app.test_run.set(True)
    app._refresh()
    finished = []
    handler = app._gcode_finished
    app._gcode_finished = lambda m: (finished.append(m), handler(m))

    def run(name, text, steps, accel=600, speed=450):
        app.gcode_vars["max_speed"].set(str(speed))
        app.gcode_vars["max_accel"].set(str(accel))
        set_text(app, text)
        program, limits = app.check_gcode()
        estimate = dashboard.gcode.estimate(program, accel * 3200 / 30)[0]
        pauses = sum(job.pause for job in program.jobs)
        finished.clear()
        app.run_button.invoke()
        assert app.gcode_run, app.gcode_result.cget("text")
        started = time.monotonic()
        pump(root, lambda: app.gcode_run is None, timeout=estimate + 10)
        took = time.monotonic() - started
        assert app.gcode_progress.cget("text") == "Finished the test run", (
            name, app.gcode_progress.cget("text"))
        assert all(m["result"] == "complete" and m["late_steps"] == 0 for m in finished), finished
        assert sum(m["emitted_steps"] for m in finished) == steps, (name, finished)
        assert len(finished) == sum(bool(job.moves) for job in program.jobs)
        moving = sum(m["planned_us"] for m in finished) / 1e6
        segments = sum(m["segments"] for m in finished)
        print(f"{name:34} {len(program.moves):5} moves, {steps:6} steps: estimated "
              f"{estimate - pauses:7.3f} s, Pico {moving:7.3f} s, {segments} segment(s), "
              f"{took:5.1f} s in all")
        # Each job ends at its last step, half a step before the estimate's stop.
        assert moving <= (estimate - pauses) * 1.10 + 0.01
        assert segments == len(finished), "it ran out of moves"
        assert all(m["cores"] == int(args.cores) for m in finished), finished
        # The motor didn't move, so the position goes back to where it was.
        pump(root, lambda: app.status["position"] == 0 and not app.status["dry"])
        assert not app.status["enabled"]
        return moving

    run("one turn each way, with a pause", "G1 X30 F1000\nG4 P500\nG1 X0", 6400)
    times = []
    for size in (300, 1, 0.5, 0.1):
        n = round(300 / size)
        times.append(run(f"300 mm in {size:g} mm lines", "G1 F6000\n" + "".join(
            f"G1 X{i * size:.4f}\n" for i in range(1, n + 1)), 32000))
    assert max(times) - min(times) < 0.005, times
    run("0.1 mm lines at 200 mm/s", "G1 F12000\n" + "".join(
        f"G1 X{i * 0.1:.4f}\n" for i in range(1, 3001)), 32000, accel=3000)
    run("1 mm reversals", "G1 F12000\n" + "G1 X1\nG1 X0\n" * 50,
        100 * 107, accel=3000)
    run("1,500 RPM", "G0 X1500\nG0 X0", 2 * 160000, accel=3000, speed=750)
    if args.file:
        app.x_only.set(True)
        text = Path(args.file).read_text()
        program = dashboard.gcode.parse(text, 3200 / 30, 450, 0, True)
        run(f"{Path(args.file).name}, X only"[:34], text,
            sum(abs(steps) for steps, _speed in program.moves))
        app.x_only.set(False)

    # Stop and Abort partway through, while moves are still being sent.
    for action, word in ((app.stop, "Stopped"), (app.abort, "Aborted")):
        for delay in (0.1, 0.7, 1.3):
            set_text(app, "G91\nG1 F6000\n" + "G1 X0.1\n" * 5000)
            pump(root, lambda: app.run_button.instate(["!disabled"]))
            finished.clear()
            app.run_button.invoke()
            end = time.monotonic() + delay
            pump(root, lambda: time.monotonic() > end)
            action()
            pump(root, lambda: app.gcode_run is None)
            assert app.gcode_progress.cget("text") == word, app.gcode_progress.cget("text")
            if finished and word == "Stopped":
                assert finished[0]["emitted_steps"] == finished[0]["planned_steps"], finished
            pump(root, lambda: app.status["position"] == 0 and not app.status["moving"]
                 and not app.status["dry"])
    print("Stop and Abort during G-code passed")
    log = app.log_box.get("1.0", "end")
    assert "queue full" not in log and "failed" not in log, log

    # G-code must not change the settings for single moves.
    values = []
    app.send("params", values.append, quiet=True)
    pump(root, lambda: values)
    assert f"{round(app.from_pico('accel', values[0]['accel']), 3):.10g}" == accel

    # Closing while it runs must leave the Pico stopped, not in dry run, and off.
    pump(root, lambda: app.run_button.instate(["!disabled"]))
    app.run_button.invoke()
    pump(root, lambda: app.status["moving"])
    close(root, app)
    root = tk.Tk()
    app = dashboard.App(root, find_port())
    pump(root, lambda: app.status)
    s = app.status
    assert not s["enabled"] and not s["moving"] and not s["dry"] and s["position"] == 0, s
    close(root, app)
    print(f"ALL PASSED on {args.cores} core(s). Driver was never enabled.")


if __name__ == "__main__":
    main()
