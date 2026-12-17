#!/usr/bin/env python3
"""End-to-end test of the motion controller, on a simulated ESP32 (build-test/sim_board).
Also the wall plotter with a pen servo (machines/wall-plotter).

The real dashboard connects to the simulator's serial port. Everything but the hardware is
the real code: the dashboard, the serial protocol, the board's G-code parser, the planner,
the step timer, and the saved config, which outlasts a restart. The test reads the
simulator's log of every pin change and checks the steps: how many, which way, and how far
apart. Needs a display (the window stays hidden). Takes about half a minute.
"""
import json
import subprocess
import sys
import tempfile
import time
import tkinter as tk
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))
import dashboard
import gcode
import machine


def pump(root, condition, timeout=4.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        try:
            root.update()
        except tk.TclError:
            pass
        if condition():
            return
        time.sleep(0.01)
    raise AssertionError("timed out")


def closed(root):
    try:
        return not root.winfo_exists()
    except tk.TclError:
        return True


def close(root, app):
    app.begin_shutdown(root.destroy)
    pump(root, lambda: closed(root), timeout=10)

SIM = HERE.parent / "build-test" / "sim_board"
HALF = [(0x98C46231 >> (4 * k)) & 0xF for k in range(8)]  # the half-step coil patterns

ONE = """# One 28BYJ-48 on a ULN2003, on four pins that aren't in a row.
[printer]
max_velocity: 10
max_accel: 20

[stepper_x]
driver: uln2003
pins: gpio25, gpio26, gpio27, gpio14
rotation_distance: 30
"""
XY = ONE.replace("# One 28BYJ-48", "# X: a 28BYJ-48") + """
[stepper_y]
driver: a4988
step_pin: gpio18
dir_pin: gpio19
enable_pin: !gpio21
microsteps: 8
full_steps_per_rotation: 2048
rotation_distance: 30
max_velocity: 5
"""


class Sim:
    def __init__(self, folder, storage):
        self.log = Path(folder) / f"pins-{time.monotonic_ns()}.log"
        self.process = subprocess.Popen([str(SIM), "--log", str(self.log), "--storage", str(storage)],
                                        stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
        self.port = self.process.stdout.readline().strip()

    def lines(self):
        return self.log.read_text().splitlines()

    def coil_steps(self, pins="25,26,27,14"):
        """(time in us, +1 or -1) for each ULN2003 step, from the coil patterns."""
        out, last = [], None
        for line in self.lines():
            parts = line.split()
            if parts[1] != "coils" or parts[2] != pins:
                continue
            pattern = int(parts[3])
            if pattern and last is not None:
                move = (HALF.index(pattern) - HALF.index(last)) % 8
                if move == 0:  # the same pattern again: the coils turned back on, no step
                    continue
                assert move in (1, 7), f"a coil pattern was skipped: {last} -> {pattern}"
                out.append((int(parts[0]), 1 if move == 1 else -1))
            last = pattern or last
        return out

    def pulses(self, pin):
        return [int(line.split()[0]) for line in self.lines() if line.split()[1:] == ["step", str(pin)]]

    def stop(self):
        self.process.kill()
        self.process.wait()


def connect(port):
    root = tk.Tk()
    root.withdraw()
    app = dashboard.App(root, port)
    pump(root, lambda: app.status and app.pico_config is not None, timeout=6)
    return root, app


def run_gcode(root, app, text, timeout=30):
    app.gcode_text.delete("1.0", "end")
    app.gcode_text.insert("1.0", text)
    pump(root, lambda: app.run_button.instate(["!disabled"]))
    app.run_button.invoke()
    pump(root, lambda: app.gcode_run is None, timeout=timeout)
    return app.gcode_progress.cget("text")


def main():
    try:
        run()
    finally:
        subprocess.run(["pkill", "-f", str(SIM)], check=False)


def run():
    if not SIM.exists():
        sys.exit(f"build {SIM} first: ./test.sh")
    folder = tempfile.TemporaryDirectory()
    dashboard.CONFIG = Path(folder.name) / "settings.json"
    storage = Path(folder.name) / "flash.bin"
    log = lambda: app.log_box.get("1.0", "end")
    spm = 4096 / 30  # X: half steps per mm

    # A new board: nothing saved. The dashboard learns it's an ESP32.
    sim = Sim(folder.name, storage)
    root, app = connect(sim.port)
    assert app.board == "esp32" and app.pico_config == "", (app.board, app.pico_config)
    # Save a config from the editor: pins that the Pico couldn't use are fine here.
    app.open_editor()
    app.editor.set_text(ONE)
    app.editor.save()
    pump(root, lambda: app.machine_source == "pico" and not app.editor.saving)
    assert storage.exists() and app.machine_name.cget("text") == "Saved on the board"
    app.editor.close()

    # G-code, parsed by the board: 3 mm out at 5 mm/s, a pause, and back.
    app.enable_button.invoke()
    pump(root, lambda: app.status["enabled"])
    progress = run_gcode(root, app, "G1 X3 F300\nG4 P200\nG0 X0\n")
    assert progress == "Finished", progress
    steps = sim.coil_steps()
    out = round(3 * spm)
    assert [d for _, d in steps] == [1] * out + [-1] * out, f"{len(steps)} steps"
    pump(root, lambda: app.status["position"] == 0 and not app.status["moving"])
    # At 5 mm/s a step is every 1.465 ms. The middle of each move runs at that speed.
    gaps = [b[0] - a[0] for a, b in zip(steps, steps[1:])]
    cruise = sorted(gaps[150:250])
    middle = cruise[len(cruise) // 2]
    assert abs(middle - 1e6 / (5 * spm)) < 60, f"cruise step gap {middle} us"
    assert min(gaps) > 1e6 / (10 * spm) * 0.8, f"a step came too soon: {min(gaps)} us"
    # The pause: at least 200 ms between the last step out and the first step back.
    turn = max(gaps)
    assert turn >= 200000, f"pause {turn} us"
    assert app.status["late_steps"] == 0 and "Line" not in log()

    # Stop in the middle of a long move: it slows down and stops, and the position is right.
    before = len(sim.coil_steps())
    app.gcode_text.delete("1.0", "end")
    app.gcode_text.insert("1.0", "G1 X100 F300\n")
    app.run_button.invoke()
    pump(root, lambda: app.status["moving"] and app.status["position"] > 300, timeout=10)
    app.stop_button.invoke()
    pump(root, lambda: app.gcode_run is None and not app.status["moving"], timeout=10)
    assert app.gcode_progress.cget("text") == "Stopped", app.gcode_progress.cget("text")
    stopped = sim.coil_steps()[before:]
    assert app.status["position"] == len(stopped) and app.status["position_certain"]
    gaps = [b[0] - a[0] for a, b in zip(stopped, stopped[1:])]
    assert gaps[-1] > gaps[len(gaps) // 2] * 1.5, "it should slow down before stopping"
    app.zero_button.invoke()
    pump(root, lambda: app.status["position"] == 0)

    # The board caps raw commands at the config's limits too: a typed `move` at 40,000
    # microsteps/s still goes no faster than max_velocity (10 mm/s).
    before = len(sim.coil_steps())
    app.send("set speed 40000")
    app.send("set accel 2000000")
    app.send("move 400")
    pump(root, lambda: app.status["moving"], timeout=5)
    pump(root, lambda: not app.status["moving"], timeout=10)
    raw = sim.coil_steps()[before:]
    gaps = [b[0] - a[0] for a, b in zip(raw, raw[1:])]
    assert len(raw) == 400 and min(gaps) > 1e6 / (10 * spm) * 0.8, f"{len(raw)} steps, gap {min(gaps)} us"
    app.send("move -400")
    pump(root, lambda: app.status["moving"], timeout=5)
    pump(root, lambda: not app.status["moving"] and app.status["position"] == 0, timeout=10)
    app.disable_button.invoke()
    pump(root, lambda: not app.status["enabled"])

    # A test run sends no steps to the pins, and the position comes back.
    before = len(sim.lines())
    app.test_run.set(True)
    app._refresh()
    assert run_gcode(root, app, "G1 X2 F600\n") == "Finished the test run"
    app.test_run.set(False)
    assert not [l for l in sim.lines()[before:] if " coils " in l and l.split()[-1] != "0"]
    pump(root, lambda: app.status["position"] == 0 and not app.status["dry"])
    close(root, app)
    sim.stop()

    # A restart keeps the saved config: the board starts with it, and nothing is sent.
    sim = Sim(folder.name, storage)
    root, app = connect(sim.port)
    pump(root, lambda: app.machine_source == "pico")
    assert app.pico_config == ONE and "Nothing is saved" not in log()

    # X and Y: Y is an A4988 at 1/8 (16,384 steps a turn), slower than X.
    app.open_editor()
    app.editor.set_text(XY)
    app.editor.save()
    pump(root, lambda: app.xy and app.machine_source == "pico" and not app.editor.saving)
    app.editor.close()
    app.enable_button.invoke()
    pump(root, lambda: app.status["enabled"])
    y_spm = 16384 / 30
    assert run_gcode(root, app, "G1 X2 Y1 F600\nG0 X0 Y0\n", timeout=40) == "Finished"
    pump(root, lambda: not app.status["moving"])
    assert app.status["position"] == 0 and app.status["position_y"] == 0
    x = sim.coil_steps()
    y = sim.pulses(18)
    assert len(x) == 2 * round(2 * spm) and len(y) == 2 * round(1 * y_spm), (len(x), len(y))
    # Y's own limit is 5 mm/s: never a Y step sooner than that allows (with a little margin).
    y_gaps = [b - a for a, b in zip(y, y[1:])]
    assert min(y_gaps) > 1e6 / (5 * y_spm) * 0.8, f"a Y step came too soon: {min(y_gaps)} us"
    # One path: at every X step on the way out, Y has made its share of steps
    # (546 Y steps for 273 X steps), within a few.
    ratio = round(y_spm) / round(2 * spm)
    worst = max(abs(sum(1 for t in y if t <= when) - ratio * (k + 1)) for k, (when, _) in enumerate(x[:round(2 * spm)]))
    assert worst <= 3, f"the axes drifted apart by {worst} Y steps"
    close(root, app)
    sim.stop()
    wall_plotter(folder.name)
    print("end-to-end tests passed (dashboard, simulated ESP32, saved config, G-code on the board, "
          "wall plotter and pen)")


def servo(sim, pin=13):
    """(time in us, pulse width) for each change of the pen servo."""
    return [(int(p[0]), int(p[3])) for p in (line.split() for line in sim.lines()) if p[1:3] == ["servo", str(pin)]]


def wall_plotter(folder):
    """The wall plotter's own config: cord lengths, pen changes with the motors stopped, the
    servo's wait, the Pen buttons, and Stop lifting the pen."""
    text = (HERE.parent.parent / "machines" / "wall-plotter" / "esp32-wall-plotter.cfg").read_text()
    sim = Sim(folder, Path(folder) / "wall.bin")
    root, app = connect(sim.port)
    app.open_editor()
    app.editor.set_text(text)
    app.editor.save()
    pump(root, lambda: app.machine.wall and app.machine_source == "pico" and not app.editor.saving)
    app.editor.close()
    pump(root, lambda: app.status.get("pen") == "up")
    assert servo(sim)[-1][1] == 1250, servo(sim)  # a new config starts with the pen up

    # The Pen buttons move it.
    app.pen_down_button.invoke()
    pump(root, lambda: servo(sim)[-1][1] == 1500)
    app.pen_up_button.invoke()
    pump(root, lambda: servo(sim)[-1][1] == 1250)

    app.enable_button.invoke()
    pump(root, lambda: app.status["enabled"])
    program = "G0 Z5\nG1 X5 Y-5 F600\nG1 Z-1\nG1 X12 Y-5\nG1 X12 Y-9\nG0 Z5\nG0 X0 Y0\n"
    changes = len(servo(sim))
    assert run_gcode(root, app, program, timeout=60) == "Finished"
    pump(root, lambda: not app.status["moving"])
    assert app.status["position"] == 0 and app.status["position_y"] == 0, "back home"
    # Each cord made exactly the steps the PC's check planned.
    spm = 4096 / 62.83
    wall = gcode.WallPlotter((-300, 400), (300, 400), 2)
    plan = gcode.parse(program, spm, 15, 0, False, (spm, 15, 0), 15, kinematics=wall, max_segments=126, pen=True)
    left, right = sim.coil_steps("25,26,27,14"), sim.coil_steps("16,17,18,19")
    assert len(left) == sum(abs(m[0]) for m in plan.moves) and len(right) == sum(abs(m[1]) for m in plan.moves)
    assert [j.pen for j in plan.jobs if j.pen] == ["down", "up"]
    # The pen went down, then up, each with the motors stopped and 300 ms before they went on.
    pen = servo(sim)[changes:]
    assert [us for _, us in pen] == [1500, 1250], pen
    times = sorted(t for t, _ in left + right)
    for when, _ in pen:
        before = [t for t in times if t < when]
        after = [t for t in times if t > when]
        assert before and after and after[0] - when >= 300000, (when, before[-1:], after[:1])

    # M2 ends the program: the lines after it aren't sent, so they can't stop it.
    changes = len(servo(sim))
    assert run_gcode(root, app, "G1 Z-1\nG0 Z5\nM2\n\nG0 X50\n") == "Finished"
    assert [us for _, us in servo(sim)[changes:]] == [1500, 1250] and app.status["position"] == 0

    # Stop lifts the pen.
    app.gcode_text.delete("1.0", "end")
    app.gcode_text.insert("1.0", "G1 Z-1\nG1 X100 Y-100 F600\n")
    app.run_button.invoke()
    pump(root, lambda: app.status["moving"] and servo(sim)[-1][1] == 1500, timeout=10)
    app.stop_button.invoke()
    pump(root, lambda: app.gcode_run is None and not app.status["moving"], timeout=10)
    assert servo(sim)[-1][1] == 1250, "Stop lifts the pen"
    close(root, app)
    sim.stop()


if __name__ == "__main__":
    main()
