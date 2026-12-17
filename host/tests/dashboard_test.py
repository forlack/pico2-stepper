#!/usr/bin/env python3
"""Tests the dashboard against a simulated Pico. Never opens a real port."""
import json
import re
import os
import pty
import subprocess
import sys
import tempfile
import threading
import time
import tkinter as tk
import tty
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import dashboard
import machine


def wiring(words):
    """The pins and drivers in `axes` words, without the motion numbers."""
    words = re.sub(r" max \S+ \S+ \S+$", "", words.removeprefix("axes "))
    return re.sub(r" (steps|mm|vel|acc) \S+", "", words)


class FakePico:
    def __init__(self, leftover=b"", saved=None):
        self.master, slave = pty.openpty()
        tty.setraw(slave)
        self.slave, self.port = slave, os.ttyname(slave)
        self.leftover = leftover  # half-typed command from another program
        self.commands, self.silent, self.reject = [], False, None
        self.params = dict(speed=800.0, accel=1600.0, start=80.0, batch_us=2000, queue_us=20000,
                           limit_us=10.0, a2=0, driver="a4988", coils="half", axes="one",
                           machine="x a4988 3 4 !2 steps 800 mm 30 max 450 600 5")  # a4988.cfg
        self.enabled = self.moving = self.never_stops = False
        self.position, self.target, self.result = 0, 0, "none"
        self.position_y, self.begin_weight = 0, None  # X/Y mode
        # Joined moves. Like the Pico, it refuses a line that doesn't fit in its queue.
        self.dry = self.joined = self.ended = False
        self.waiting, self.moved, self.per_status = [], [], 40
        self.fail_moves_after = self.begin_accel = self.saved_position = None
        self.refused = 0
        # The config saved in flash, and what `cfg begin` and `cfg + LINE` have sent since.
        self.saved, self.upload, self.can_save = None, None, True
        if saved:  # like the Pico, it starts with the saved wiring
            self.saved = saved
            self.use_axes(machine.parse(saved).words().split())
        threading.Thread(target=self.run, daemon=True).start()

    def out(self, **message):
        os.write(self.master, (json.dumps(message) + "\n").encode())

    def state(self, kind):
        xy = dict(axes="xy", position_y=self.position_y, late_steps=0) if self.xy else {}
        self.out(type=kind, **xy, moving=self.moving, enabled=self.enabled, dry=self.dry,
                 joined=self.joined, free_moves=256 - len(self.waiting) if self.joined else 0,
                 position=self.position, position_certain=True,
                 planned_speed=self.params["speed"] if self.moving else 0.0,
                 planned_steps=abs(self.target), emitted_steps=abs(self.target),
                 planned_us=1000000, elapsed_us=1000300,
                 queued_packets=10 if self.moving else 0, result=self.result)

    def work(self):
        """Carry out some joined moves. Called for each status, so it takes a while."""
        if not self.joined or (len(self.waiting) < 32 and not self.ended):
            return
        for *steps, _speed in self.waiting[:self.per_status]:
            self.position += steps[0]
            if self.xy:
                self.position_y += steps[1]
        self.moved += self.waiting[:self.per_status]
        del self.waiting[:self.per_status]
        if self.ended and not self.waiting:
            self.finish("complete")

    def handle_joined(self, cmd, args):
        if cmd == "join" and args[0] == "begin":
            if self.moving or not (self.enabled or self.dry):
                return self.out(type="error", message="can't begin")
            self.joined = self.moving = True
            self.ended, self.target, self.waiting = False, 0, []
            self.begin_accel = float(args[1])
            self.begin_weight = float(args[2]) if self.xy and len(args) > 2 else None
        elif not self.joined or self.ended:
            return self.out(type="error", message="joined moves are ending")
        elif cmd == "join":
            self.ended = True
        else:
            if self.xy:
                moves = [(int(x), int(y), float(v)) for x, y, v in zip(args[::3], args[1::3], args[2::3])]
            else:
                moves = [(int(s), float(v)) for s, v in zip(args[::2], args[1::2])]
            done = len(self.moved) + len(self.waiting)
            if self.fail_moves_after is not None and done >= self.fail_moves_after:
                return self.out(type="error", message="bad joined move")
            if len(moves) > (8 if self.xy else 16) or len(moves) > 256 - len(self.waiting):
                self.refused += 1
                return self.out(type="error", message="queue full")
            self.waiting += moves
        self.out(type="joined", free_moves=256 - len(self.waiting))

    def finish(self, result):
        self.joined = False
        self.waiting = []
        if self.moving:
            self.moving, self.result = False, result
            self.position += self.target
            self.state("finished")

    def run(self):
        buffer = self.leftover
        while True:
            try:
                buffer += os.read(self.master, 1024)
            except OSError:
                return
            *lines, buffer = buffer.split(b"\n")
            for line in lines:
                if not self.silent:
                    self.handle(line.decode())

    @property
    def xy(self):
        return self.params.get("axes") == "xy"

    def use_axes(self, args):
        xy = "y" in args
        self.params.update(machine=" ".join(args), axes="xy" if xy else "one",
                           driver="none" if xy else args[1])
        if args[1] == "uln2003":
            self.params["coils"] = args[3]

    def handle_cfg(self, line):
        cmd, *args = line.split()
        if not self.can_save:  # older firmware
            return self.out(type="error", message="unknown command: try help")
        if line.startswith("cfg +"):
            if self.upload is None:
                return self.out(type="error", message="send cfg begin first")
            self.upload.append(line[6:])
        elif not args:
            if self.saved is None:
                return self.out(type="cfg", saved=False)
            return self.out(type="cfg", saved=True, axes=self.params["machine"], text=self.saved)
        elif args[0] == "begin":
            self.upload = []
        elif args[0] == "save":
            if self.upload is None:
                return self.out(type="error", message="send cfg begin and the lines first")
            if self.enabled or self.moving:
                return self.out(type="error", message="disable the driver first")
            self.use_axes(args[1:])
            self.saved = "".join(line + "\n" for line in self.upload)
            self.upload = None
            return self.out(type="params", **self.params)
        self.out(type="ok")

    def handle(self, line):
        # Older firmware took 96 characters for one motor, and config lines are new.
        if len(line) >= 256 or (len(line) >= 96 and not self.xy and not line.startswith(("cfg", "axes"))):
            return self.out(type="error", message="line too long")
        self.commands.append(line)
        if line.split()[0] == "cfg":
            return self.handle_cfg(line)
        cmd, *args = line.split()
        if cmd == "status":
            self.state("status")
            return self.work()
        if cmd in ("j", "join"):
            return self.handle_joined(cmd, args)
        if cmd == "dry":
            if self.moving or (args[0] == "on" and self.enabled):
                return self.out(type="error", message="not now")
            if args[0] == "on":
                self.saved_position = self.position
            elif self.dry:
                self.position = self.saved_position
            self.dry = args[0] == "on"
        if cmd == "zero":
            self.position = 0
        if cmd == "set":
            if args[0] == self.reject:
                return self.out(type="error", message="rejected")
            self.params[args[0]] = float(args[1])
        if cmd == "axes" and args:  # like the Pico: the words come back in params
            if self.enabled or self.moving:
                return self.out(type="error", message="disable the driver first")
            self.use_axes(args)
        if cmd == "zero":
            self.position_y = 0
        if cmd in ("set", "params", "axes"):
            return self.out(type="params", **self.params)
        if cmd == "disable" and self.moving:
            return self.out(type="error", message="moving")
        if cmd in ("enable", "disable"):
            self.enabled = cmd == "enable"
        if cmd == "move":
            self.target, self.moving = int(args[0]), True
        self.out(type="ok")
        if cmd == "abort" or (cmd == "stop" and not self.never_stops):
            self.finish("aborted" if cmd == "abort" else "stopped")

    def sent(self, word):
        return [c for c in self.commands if c.split()[0] == word]


SHOW = len(sys.argv) > 1  # only a screenshot needs the window on the screen


def new_root():
    root = tk.Tk()
    if not SHOW:
        root.withdraw()  # the tests work the same without showing it
    return root


def open_app(fake):
    root = new_root()
    app = dashboard.App(root, fake.port)
    # Connected, settings read, and the board's saved config read (so any `axes` has gone).
    pump(root, lambda: app.status and app.vars["speed"].get() and app.pico_config is not None)
    pump(root, lambda: not app.link.pending)
    return root, app


def pump(root, condition, timeout=4.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        try:
            root.update()
        except tk.TclError:
            pass  # window closed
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


def set_text(app, text):
    app.gcode_text.delete("1.0", "end")
    app.gcode_text.insert("1.0", text)


def test_gcode():
    """At 1/4 microstepping and 30 mm per turn, 1 mm is 26.67 microsteps."""
    result = lambda: app.gcode_result.cget("text")
    progress = lambda: app.gcode_progress.cget("text")
    fake = FakePico()
    root, app = open_app(fake)
    assert app.steps_per_turn == 800 and app.machine_path.name == "a4988.cfg"

    # Check works with the driver off, but Run doesn't.
    assert app.run_button.instate(["disabled"])
    set_text(app, "G1 X30 F1000\nG0 X0")
    app.check_gcode()
    assert "2 moves, 60.0 mm, from X0.000 to X0.000" in result() and "RPM" not in result()
    set_text(app, "G1 X3000 F99999")
    app.check_gcode()
    assert "450.0 mm/s" in result() and "1 moves slowed to the max speed (lines 1)" in result()
    for text, words in (("G0 X1\nG28", "Line 2: G28 needs"), ("G0 X0", "nothing to run"),
                        ("G28\n" * 30, "and more")):
        set_text(app, text)
        assert app.check_gcode() is None and words in result(), result()
    app.run_gcode()
    assert not fake.sent("join") and app.gcode_run is None

    # The limits come from the config, in mm: [printer] and each axis's own.
    assert app.gcode_boxes["max_velocity"].cget("text") == "450 mm/s"
    assert app.gcode_rates["max_velocity"].cget("text") == "12,000 µsteps/s  (F27,000)"
    assert app.gcode_boxes["max_accel"].cget("text") == "600 mm/s²"
    slow = write_config("slow.cfg", (machine.CONFIG_DIR / "a4988.cfg").read_text()
                        .replace("max_velocity: 450", "max_velocity: 100"))
    assert app.change_machine(slow)
    assert app.gcode_rates["max_velocity"].cget("text") == "2,667 µsteps/s  (F6,000)"
    set_text(app, "G1 X3000 F99999")
    app.check_gcode()
    saved = json.loads(dashboard.CONFIG.read_text())
    assert saved["gcode"] == dict(cores=1) and saved["machine"] == str(slow)
    assert "100.0 mm/s" in result()
    # A limit the Pico can't reach is reported, and nothing runs.
    fast = write_config("fast.cfg", (machine.CONFIG_DIR / "a4988.cfg").read_text()
                        .replace("max_accel: 600", "max_accel: 900000"))
    assert app.change_machine(fast)
    assert app.check_gcode() is None and "max_accel is too high for X" in result(), result()
    assert app.change_machine(slow)

    # More moves than fit in the Pico's queue, then a pause, then back.
    app.enable_button.invoke()
    pump(root, lambda: app.run_button.instate(["!disabled"]))
    fake.position = 80
    out = "".join(f"G1 X{3 + i * 0.1:.1f}\n" for i in range(1, 1501))
    set_text(app, "G1 F3000 X3\n" + out + "G4 P300\nG0 X3")
    accel = fake.params["accel"]
    app.run_button.invoke()
    assert app.run_button.instate(["disabled"]) and app.forward.instate(["disabled"])
    pump(root, lambda: "Pausing for 0.3 s" in progress(), timeout=20)
    assert not fake.moving and fake.position == 80 + 4000 and len(fake.sent("join")) == 2
    pump(root, lambda: progress() == "Finished")
    assert fake.position == 80 and not fake.refused and len(fake.sent("join")) == 4
    assert sum(steps for steps, _ in fake.moved) == 0 and len(fake.moved) == 1501
    assert abs(fake.moved[0][1] - 50 * 800 / 30) < 0.01  # F3000 is 50 mm/s
    assert abs(fake.moved[-1][1] - 50 * 800 / 30) < 0.01  # G0 keeps using F3000
    assert fake.params["cores"] == 1
    assert abs(fake.begin_accel - 16000) < 0.01 and fake.params["accel"] == accel
    assert all(len(c) <= 95 for c in fake.commands)

    # Run just after Zero position uses the new position. Two cores is saved.
    app.cores.set("2")
    app._save_config()
    assert json.loads(dashboard.CONFIG.read_text())["gcode"]["cores"] == 2
    fake.position = 5000
    set_text(app, "G0 X30")
    pump(root, lambda: app.status["position"] == 5000)
    app.zero_button.invoke()
    app.run_button.invoke()
    pump(root, lambda: progress() == "Finished" and app.gcode_run is None and fake.position)
    assert fake.position == 800 and fake.params["cores"] == 2, fake.position

    # Stop and Abort while moving, pausing, and before it starts.
    long = "G91\n" + "G0 X1\n" * 3000
    for action, word in ((app.stop, "Stopped"), (app.abort, "Aborted")):
        set_text(app, long)
        app.run_button.invoke()
        pump(root, lambda: len(fake.moved) > 2000 or "sent 5" in progress())
        action()
        pump(root, lambda: app.gcode_run is None)
        assert progress() == word and not fake.moving, progress()
        sent = len(fake.sent("j"))
        end = time.monotonic() + 0.3
        pump(root, lambda: time.monotonic() > end)
        assert len(fake.sent("j")) == sent, "moves were sent after " + word
        begins = len(fake.sent("join"))
        set_text(app, "G4 S5\nG91\nG0 X5")
        pump(root, lambda: app.run_button.instate(["!disabled"]))
        app.run_button.invoke()
        pump(root, lambda: "Pausing" in progress())
        action()
        assert app.gcode_run is None and progress() == "Stopped"
        set_text(app, "G91\nG0 X5")
        pump(root, lambda: app.run_button.instate(["!disabled"]))
        app.run_button.invoke()
        action()
        end = time.monotonic() + 0.3
        pump(root, lambda: time.monotonic() > end)
        assert len(fake.sent("join")) == begins and not fake.moving

    # A refused setting, or moves refused partway.
    set_text(app, long)
    fake.reject = "limit_us"
    pump(root, lambda: app.run_button.instate(["!disabled"]))
    begins = len(fake.sent("join"))
    app.run_button.invoke()
    pump(root, lambda: "refused a setting" in progress())
    fake.reject = None
    assert len(fake.sent("join")) == begins
    fake.moved, fake.fail_moves_after = [], 600
    pump(root, lambda: app.run_button.instate(["!disabled"]))
    app.run_button.invoke()
    pump(root, lambda: app.gcode_run is None and app.status["result"] == "stopped")
    fake.fail_moves_after = None
    log = app.log_box.get("1.0", "end")
    assert log.count("refused some G-code moves") == 1 and not fake.moving and not fake.refused

    # It stops by itself if the Pico reports a problem.
    pump(root, lambda: app.run_button.instate(["!disabled"]))
    app.run_button.invoke()
    pump(root, lambda: fake.moving)
    fake.finish("underrun")
    pump(root, lambda: "underrun" in progress() and app.gcode_run is None)

    # Closing while it runs stops, then turns the driver off.
    pump(root, lambda: app.run_button.instate(["!disabled"]))
    app.run_button.invoke()
    pump(root, lambda: fake.moving)
    close(root, app)
    actions = [c for c in fake.commands if c in ("stop", "abort", "disable")]
    assert actions[-2:] == ["stop", "disable"] and not fake.enabled and not fake.moving

    # A test run never turns the driver on, and puts the position back.
    fake = FakePico()
    fake.position = 400
    root, app = open_app(fake)
    assert app.machine.max_velocity == 100 and app.cores.get() == "2"  # saved
    set_text(app, "G91\n" + "G0 X1\n" * 300)
    app.test_run.set(True)
    app._refresh()
    app.run_button.invoke()
    pump(root, lambda: fake.dry and fake.moving)
    assert app.enable_button.instate(["disabled"])
    pump(root, lambda: progress() == "Finished the test run" and not fake.dry)
    pump(root, lambda: app.status["position"] == 400 and not app.status["dry"])
    assert len(fake.moved) == 300 and not fake.sent("enable")
    app.enable_button.invoke()  # with the driver on, only a real run is allowed
    pump(root, lambda: app.status["enabled"] and app.run_button.instate(["disabled"]))
    app.disable_button.invoke()
    pump(root, lambda: app.run_button.instate(["!disabled"]))
    app.run_button.invoke()
    pump(root, lambda: fake.dry and fake.moving)
    close(root, app)
    assert not fake.dry and not fake.enabled and not fake.moving

    # Losing the Pico ends the run.
    fake = FakePico()
    root, app = open_app(fake)
    app.enable_button.invoke()
    set_text(app, long)
    pump(root, lambda: app.run_button.instate(["!disabled"]))
    app.run_button.invoke()
    pump(root, lambda: fake.moving)
    fake.silent = True
    pump(root, lambda: app.link is None, timeout=6)
    assert app.gcode_run is None and "lost connection" in progress()

    # Opening a file, and X only.
    path = dashboard.CONFIG.parent / "test.gcode"
    path.write_text("G10 L20 P0 X0 Y0\nG1 X30 Y5 F1000\nM84\n")
    app.load_gcode(path)
    assert "Line 1: Y isn't supported" in result()
    app.x_only.set(True)
    app.check_gcode()
    assert "1 moves, 30.0 mm" in result() and "skipped parts of 3 lines" in result()
    app.load_gcode(path.parent / "missing.gcode")
    assert "Can't open" in app.log_box.get("1.0", "end")
    close(root, app)
    dashboard.CONFIG.write_text('{"gcode": {"max_rpm": "x", "cores": 7}}')  # older or broken
    root, app = open_app(FakePico())
    assert app.cores.get() == "1" and app.machine_path.name == "a4988.cfg"
    close(root, app)
    dashboard.CONFIG.unlink()


def write_config(name, text):
    path = dashboard.CONFIG.parent / name
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)
    return path


XY_CONFIG = """
[printer]
max_velocity: 450
max_accel: 600
[stepper_x]
driver: uln2003
pins: gpio6, gpio7, gpio8, gpio9
rotation_distance: 30
[stepper_y]
driver: a4988
step_pin: gpio3
dir_pin: gpio4
enable_pin: !gpio2
microsteps: 4
full_steps_per_rotation: 2048
rotation_distance: 30
max_velocity: 30
"""


def test_xy():
    """X: 28BYJ-48 on the ULN2003 (4,096 half steps a turn). Y: bipolar 28BYJ-48 on the
    A4988 at 1/4 (8,192 a turn). Both 30 mm a turn."""
    result = lambda: app.gcode_result.cget("text")
    path = write_config("xy.cfg", XY_CONFIG)
    fake = FakePico()
    root, app = open_app(fake)
    assert not app.y_summary.grid_info()  # hidden with one motor
    app.change_machine(path)
    pump(root, lambda: fake.xy and wiring(fake.params["machine"]) == "x uln2003 6 half y a4988 3 4 !2")
    assert app.xy and app.y_steps_per_turn == 8192 and app.steps_per_turn == 4096
    assert app.x_label.cget("text") == "X" and app.machine_name.cget("text") == "xy.cfg, not saved"
    assert app.y_summary.cget("text") == "A4988: STEP 3, DIR 4, EN !2 · 1/4 · 8,192/turn"
    # A bad file changes nothing.
    bad = write_config("bad.cfg", XY_CONFIG.replace("step_pin: gpio3", "step_pin: gpio7"))
    app.change_machine(bad)
    assert app.machine_path == path and "gpio7 is used twice" in app.log_box.get("1.0", "end")
    assert fake.sent("axes") == ["axes " + app.machine.words()]

    # A Y jog is a joined move of Y alone, in Y's own microsteps.
    app.enable_button.invoke()
    pump(root, lambda: app.status["enabled"] and app.forward.instate(["!disabled"]))
    assert not app.can_change_machine() and not app.change_machine(path)
    app.move_axis.set("Y")
    app.unit.set("turns")
    app.distance.set("1")
    app.vars["speed"].set("30")
    app.start_move(-1)
    pump(root, lambda: fake.moved and not fake.moving, timeout=8)
    # Speeds along the path in X microsteps: a Y microstep counts as 0.5 (4,096 vs 8,192 a turn).
    assert fake.moved[-1] == (0, -8192, 30 * 8192 / 60 * 0.5) and fake.begin_weight == 0.5
    assert fake.position == 0 and fake.position_y == -8192

    # G-code: X and Y together, along the path in X microsteps.
    pump(root, lambda: app.status.get("position_y") == -8192 and not app.status["moving"])
    set_text(app, "G1 X30 Y30 F600\nG0 X0 Y-30")
    assert app.check_gcode() and "from X0.000 Y-30.000 to X0.000 Y-30.000" in result(), result()
    app.run_button.invoke()
    pump(root, lambda: app.gcode_progress.cget("text") == "Finished", timeout=10)
    assert fake.moved[-2][:2] == (4096, 16384) and fake.moved[-1][:2] == (-4096, -16384)
    assert abs(fake.moved[-2][2] - 10 * 4096 / 30) < 0.01  # 10 mm/s in X microsteps
    assert fake.begin_weight == 0.5 and fake.sent("set")[-1].startswith("set corner")
    assert fake.position == 0 and fake.position_y == -8192
    saved = json.loads(dashboard.CONFIG.read_text())
    assert saved["machine"] == str(path) and "driver" not in saved
    app.send("disable")
    pump(root, lambda: not app.status["enabled"])
    close(root, app)

    # A reset Pico starts with one motor, so the dashboard sends the machine again.
    fake = FakePico()
    root, app = open_app(fake)
    pump(root, lambda: fake.xy)
    app.change_machine(machine.CONFIG_DIR / "xy-two-uln2003.cfg")
    pump(root, lambda: wiring(fake.params["machine"]) == "x uln2003 6 half y uln2003 10 half")
    assert app.y_steps_per_turn == 4096
    # Editing the file and using it again sends it again.
    path.write_text(XY_CONFIG.replace("gpio6, gpio7, gpio8, gpio9", "gpio13, gpio12, gpio11, gpio10"))
    app.change_machine(path)
    pump(root, lambda: wiring(fake.params["machine"]) == "x uln2003 10 half rev y a4988 3 4 !2")
    app.change_machine(machine.CONFIG_DIR / "byj-uln2003.cfg")
    pump(root, lambda: not fake.xy and fake.params["driver"] == "uln2003")
    assert not app.xy and app.x_label.cget("text") == "Motor"
    close(root, app)
    dashboard.CONFIG.unlink()


def test_saved_config():
    """The Pico keeps the config: the dashboard reads it on connect, and the editor saves it."""
    log = lambda: app.log_box.get("1.0", "end")
    xy_text = (machine.CONFIG_DIR / "xy-byj.cfg").read_text().replace(
        "# X/Y:", "# X/Y \"quoted\"\tµ:")  # a tab, quotes and UTF-8 come back as they were
    fake = FakePico()
    root, app = open_app(fake)
    pump(root, lambda: app.pico_config == "")
    assert "Nothing is saved on this board yet. Using a4988.cfg" in log()
    assert app.machine_name.cget("text") == "a4988.cfg, not saved"

    # The editor starts with the config in use, and checks before it saves.
    app.open_editor()
    editor = app.editor
    assert editor.get_text() == (machine.CONFIG_DIR / "a4988.cfg").read_text()
    editor.set_text(xy_text.replace("step_pin: gpio3", "step_pin: gpio7"))
    editor.save()
    assert "gpio7 is used twice" in editor.result.cget("text") and not fake.sent("cfg begin")
    editor.set_text(xy_text + "# " + "x" * 240 + "\n")
    assert editor.check() is None and "too long for the Pico" in editor.result.cget("text")
    editor.set_text(xy_text)
    editor.save()
    pump(root, lambda: fake.saved and app.machine_source == "pico" and not editor.saving)
    assert fake.saved == xy_text and fake.xy and not fake.sent("axes")
    assert wiring(fake.params["machine"]) == "x uln2003 6 half y a4988 3 4 !2"
    assert app.xy and app.steps_per_turn == 4096 and app.y_steps_per_turn == 16384
    assert app.machine_name.cget("text") == "Saved on the board"
    assert "Saved on the board, and in use." in editor.result.cget("text")

    # Only with the driver off.
    app.enable_button.invoke()
    pump(root, lambda: app.status["enabled"])
    assert editor.save_button.instate(["disabled"]) and "driver off" in editor.hint.cget("text")
    app.send("disable")
    pump(root, lambda: not app.status["enabled"] and editor.save_button.instate(["!disabled"]))

    # Use without saving, then Revert goes back to the saved text.
    editor.load_file(machine.CONFIG_DIR / "byj-uln2003.cfg")
    editor.use()
    pump(root, lambda: fake.params["driver"] == "uln2003")
    assert app.machine_source == "edited" and app.machine_name.cget("text") == "Edited, not saved"
    assert fake.saved == xy_text
    editor.revert()
    assert editor.get_text() == xy_text
    editor.close()
    assert app.editor is None
    close(root, app)

    # A Pico with a saved config: the dashboard uses it, and sends nothing.
    fake = FakePico(saved=xy_text)
    root, app = open_app(fake)
    pump(root, lambda: app.machine_source == "pico")
    assert app.xy and app.machine_name.cget("text") == "Saved on the board" and not fake.sent("axes")
    close(root, app)
    # Without a connection it shows what it last read from the Pico.
    assert app._load_machine(None)[3] == "pico" and app.machine_label() == "From the board (last read)"

    # A Pico without one gets the last config read from another, but it isn't saved there.
    fake = FakePico()
    root, app = open_app(fake)
    pump(root, lambda: fake.sent("axes"))
    assert [wiring(c) for c in fake.sent("axes")] == ["x uln2003 6 half y a4988 3 4 !2"]
    assert app.machine_source == "edited" and fake.saved is None
    close(root, app)

    # --config uses the file instead.
    fake = FakePico(saved=xy_text)
    root = new_root()
    app = dashboard.App(root, fake.port, str(machine.CONFIG_DIR / "a4988.cfg"))
    pump(root, lambda: fake.sent("axes"))
    assert [wiring(c) for c in fake.sent("axes")] == ["x a4988 3 4 !2"] and "(--config)" in log()
    assert app.machine_source == "file" and fake.saved == xy_text
    close(root, app)

    # Older firmware can't save one: the dashboard sends its own config, as before.
    fake = FakePico()
    fake.can_save = False
    root, app = open_app(fake)
    pump(root, lambda: app.pico_config is False)
    assert "can't keep a config" in log() and app.machine_source == "file"  # --config's, above
    assert not fake.sent("axes")  # the Pico already has the A4988
    app.open_editor()
    assert app.editor.save_button.instate(["disabled"]) and "flash the new firmware" in app.editor.hint.cget("text")
    close(root, app)
    dashboard.CONFIG.unlink()


def main():
    warnings = []
    folder = tempfile.TemporaryDirectory()
    dashboard.CONFIG = Path(folder.name) / "new" / "settings.json"  # not the real one
    dashboard.messagebox.showwarning = lambda *args: warnings.append(args)

    test_gcode()
    test_xy()
    test_saved_config()
    warnings.clear()  # it tests losing the connection

    # Batch counts from the C++ planner for the original 25,600-step move.
    original = dict(speed=6000, accel=8000, start=80, queue_us=20000, limit_us=10, a2=0)
    for batch_us, actual in ((2000, 2483), (20000, 250), (83000, 61), (100000, 51)):
        batches, seconds, queued = dashboard.estimate_move(25600, {**original, "batch_us": batch_us})
        assert abs(batches - actual) <= 2 and abs(seconds - 4.9968) < 0.001
        assert queued == (10 if batch_us == 2000 else 4)
    # A2 counts come from the C++ planner too. The estimate is within about 10%.
    for steps, speed, accel, limit_us, actual in (
            (25600, 6000, 8000, 2, 928), (25600, 6000, 8000, 10, 627),
            (100000, 50000, 100000, 2, 684), (300000, 150000, 2000000, 25, 289)):
        values = dict(original, speed=speed, accel=accel, batch_us=2000, limit_us=limit_us, a2=1)
        assert abs(dashboard.estimate_move(steps, values)[0] / actual - 1) <= 0.11, values
    fast = dict(original, speed=150000, accel=2000000, batch_us=500, queue_us=100000)
    assert dashboard.estimate_move(1000000, fast)[2] == 128  # never more than the ring
    assert dashboard.estimate_move(1, {**original, "batch_us": 2000})[::2] == (1, 1)

    # A half-typed command must not run. Buttons follow the state.
    fake = FakePico(leftover=b"move 800")
    root, app = open_app(fake)
    assert not fake.sent("move")
    assert [app.vars[n].get() for n in ("speed", "accel", "start")] == ["60", "120", "6"]
    assert app.forward.instate(["disabled"])
    app.enable_button.invoke()
    pump(root, lambda: app.forward.instate(["!disabled"]))

    # Settings are all sent before the move, and the units are right.
    app.vars["speed"].set("90")  # RPM: 1,200 microsteps/s at 1/4
    app.distance.set("2.5")
    app.forward.invoke()
    pump(root, lambda: app.status["moving"])
    assert fake.sent("move") == ["move 2000"] and fake.params["speed"] == 1200
    assert len([c for c in fake.commands[:fake.commands.index("move 2000")]
                if c.startswith("set ")]) == 6
    assert fake.params["a2"] == 1 and fake.params["queue_us"] == 20000
    assert app.forward.instate(["disabled"]) and app.disable_button.instate(["disabled"])
    pump(root, lambda: "10 of 128 batches" in app.queue_label.cget("text")
         and "80 of 1,024 bytes" in app.queue_label.cget("text"))
    assert "batches" in app.estimate.cget("text")
    app.distance.set("bad")
    assert "check" in app.estimate.cget("text")
    app.distance.set("2.5")
    if SHOW:  # optional screenshot path
        pump(root, lambda: True)
        end = time.monotonic() + 0.7
        pump(root, lambda: time.monotonic() > end)
        subprocess.run(["import", "-window", str(root.winfo_id()), sys.argv[1]], timeout=10)
    fake.finish("complete")
    pump(root, lambda: app.forward.instate(["!disabled"]))

    # Always A2. The timing limit changes the estimate, and is sent with the move.
    assert "batch_us" not in app.spinboxes and "queue_us" not in app.spinboxes
    before = app.estimate.cget("text")
    app.vars["limit_us"].set("5")
    assert app.estimate.cget("text") != before
    app.unit.set("microsteps")
    app.distance.set("300")
    app.back.invoke()
    pump(root, lambda: app.status["moving"])
    assert fake.sent("move")[-1] == "move -300"
    assert fake.params["a2"] == 1 and fake.params["limit_us"] == 5
    app.stop_button.invoke()
    pump(root, lambda: app.status["result"] == "stopped")

    # Bad input, a rejected setting, or Stop/Abort before the move: no move.
    moves = len(fake.sent("move"))
    for bad in ("", "abc", "0", "-5", "nan", "inf", "1e30"):
        app.distance.set(bad)
        app.start_move(1)
        assert app.move_token is None, bad
    app.distance.set("100")
    for bad in ("", "nan", "0", "11251"):  # 11,250 RPM is the limit at 1/4
        app.vars["speed"].set(bad)
        app.start_move(1)
        assert app.move_token is None, bad
    app.vars["speed"].set("75")
    fake.reject = "accel"
    app.start_move(1)
    pump(root, lambda: app.move_token is None)
    fake.reject = None
    for cancel in (app.stop, app.abort):
        app.start_move(1)
        cancel()
        end = time.monotonic() + 0.4
        pump(root, lambda: time.monotonic() > end)
    app.vars["limit_us"].set("26")
    app.start_move(1)
    assert app.move_token is None
    app.vars["limit_us"].set("10")
    assert len(fake.sent("move")) == moves

    # Closing during a move stops, then disables, then closes.
    app.start_move(1)
    pump(root, lambda: app.status["moving"])
    close(root, app)
    actions = [c for c in fake.commands if c in ("stop", "abort", "disable")]
    assert actions[-2:] == ["stop", "disable"] and not fake.enabled and not warnings

    # If it will not stop in time, closing aborts it first.
    dashboard.BRAKE_TIMEOUT = 0.5
    fake = FakePico()
    root, app = open_app(fake)
    app.enable()
    pump(root, lambda: app.status["enabled"])
    fake.never_stops = True
    app.start_move(1)
    pump(root, lambda: app.status["moving"])
    close(root, app)
    assert [c for c in fake.commands if c in ("stop", "abort", "disable")] == ["stop", "abort", "disable"]
    assert not warnings

    # A Pico that stops answering: warn, then still close.
    fake = FakePico()
    root, app = open_app(fake)
    fake.silent = True
    close(root, app)
    assert len(warnings) == 1

    # Microstepping keeps the shaft motion the same, is saved, and needs the driver off.
    # A config with limits too high to matter, so the Pico's own limits show.
    unlimited = (machine.CONFIG_DIR / "a4988.cfg").read_text().replace("max_velocity: 450", "max_velocity: 100000")
    fast = write_config("fast.cfg", unlimited)
    fine = write_config("fine.cfg", unlimited.replace("microsteps: 4", "microsteps: 16"))
    fake = FakePico()
    root, app = open_app(fake)
    assert app.steps_per_turn == 800
    assert app.rate_labels["speed"].cget("text") == "800 µsteps/s"
    # Jog settings are clamped to the config's limits, as G-code is: 450 mm/s at 30 mm a turn
    # is 900 RPM (12,000 microsteps/s), and 600 mm/s² is 1,200 RPM/s.
    app.vars["speed"].set("1000")
    app.vars["accel"].set("5000")
    settings = app.read_settings()
    assert settings["speed"] == 12000 and settings["accel"] == 16000, settings
    assert app.clamped == ["Jogging at 900 RPM, the config's max_velocity (1,000 RPM set)",
                           "Accelerating at 1,200 RPM/s, the config's max_accel (5,000 RPM/s set)"], app.clamped
    assert app.vars["speed"].get() == "1000"  # the box keeps what was typed
    app.vars["speed"].set("60")
    app.vars["accel"].set("120")
    assert app.change_machine(fast)
    app.vars["speed"].set("11250")
    assert app.read_settings()["speed"] == 150000
    app.vars["speed"].set("60")
    app.unit.set("microsteps")
    app.distance.set("400")
    app.change_machine(fine)
    pump(root, lambda: fake.params["start"] == 320)
    assert fake.params["speed"] == 3200 and fake.params["accel"] == 6400
    assert [app.vars[n].get() for n in ("speed", "accel", "start")] == ["60", "120", "6"]
    assert app.distance.get() == "1600"
    assert app.rate_labels["speed"].cget("text") == "3,200 µsteps/s"
    app.vars["speed"].set("2812.5")  # the limit is lower in RPM at 1/16
    assert app.read_settings()["speed"] == 150000
    app.vars["speed"].set("2813")
    try:
        app.read_settings()
        raise SystemExit("2813 RPM should be rejected at 1/16")
    except ValueError as error:
        assert "2,812.5 at 1/16 microstepping" in str(error), error
    app.vars["speed"].set("60")
    app.enable()
    pump(root, lambda: app.status["enabled"] and not app.can_change_machine())
    assert not app.change_machine(machine.CONFIG_DIR / "a4988.cfg")
    assert app.steps_per_turn == 3200 and app.machine_path.name == "fine.cfg"
    app.unit.set("turns")
    app.distance.set("1")
    app.start_move(1)
    pump(root, lambda: app.status["moving"])
    assert fake.sent("move") == ["move 3200"]
    close(root, app)
    root, app = open_app(fake)
    assert app.steps_per_turn == 3200 and app.vars["speed"].get() == "60"
    close(root, app)
    for text in ("broken", "[]", '{"microsteps": 5}', '{"machine": "/no/such.cfg"}'):
        dashboard.CONFIG.write_text(text)
        assert app._load_machine(None)[0].name == "a4988.cfg"
    assert "Can't open /no/such.cfg" in app.early_log[-1]
    # Settings from before config files pick the matching example.
    dashboard.CONFIG.write_text('{"driver": "uln2003", "y_driver": "byj_a4988"}')
    assert app._load_machine(None)[0].name == "xy-byj.cfg"
    dashboard.CONFIG.write_text('{"driver": "byj_a4988"}')
    assert app._load_machine(None)[0].name == "byj-bipolar-a4988.cfg"
    dashboard.CONFIG.unlink()

    # 28BYJ-48 on a ULN2003: the Pico is told, and one turn is 4,096 half steps.
    fake = FakePico()
    root, app = open_app(fake)
    assert not fake.sent("axes")  # the Pico already has the A4988
    app.change_machine(machine.CONFIG_DIR / "byj-uln2003.cfg")
    pump(root, lambda: fake.params["driver"] == "uln2003")
    assert fake.params["coils"] == "half" and app.steps_per_turn == 4096
    app.enable()
    pump(root, lambda: app.status["enabled"] and not app.can_change_machine())
    app.unit.set("turns")
    app.distance.set("1")
    app.start_move(1)  # 60 RPM: over the config's 20 RPM (10 mm/s at 30 mm a turn)
    pump(root, lambda: fake.sent("move"))
    assert fake.sent("move") == ["move 4096"]
    assert abs(fake.params["speed"] - 20 * 4096 / 60) < 0.01  # sent at 20 RPM
    assert "Jogging at 20 RPM, the config's max_velocity (60 RPM set)" in app.log_box.get("1.0", "end")
    close(root, app)
    # A reset Pico starts with the A4988, so the dashboard sends the machine again.
    fake = FakePico()
    root, app = open_app(fake)
    pump(root, lambda: fake.params["driver"] == "uln2003")
    full = write_config("full.cfg", (machine.CONFIG_DIR / "byj-uln2003.cfg").read_text()
                        .replace("stepping: half", "stepping: full"))
    app.change_machine(full)
    pump(root, lambda: fake.params["coils"] == "full")
    assert app.steps_per_turn == 2048
    app.unit.set("turns")
    app.distance.set("5")
    assert app.read_inputs(1)[1] == 10240
    app.change_machine(machine.CONFIG_DIR / "a4988.cfg")
    pump(root, lambda: fake.params["driver"] == "a4988")
    assert app.steps_per_turn == 800
    # The bipolar 28BYJ-48 is an A4988 to the Pico: only steps per turn differ.
    app.change_machine(machine.CONFIG_DIR / "byj-bipolar-a4988.cfg")
    assert app.steps_per_turn == 2048 * 8
    close(root, app)
    fake = FakePico()
    root, app = open_app(fake)
    assert app.machine_path.name == "byj-bipolar-a4988.cfg" and app.steps_per_turn == 16384
    # The same A4988 pins, but its steps per turn and limits are new to the Pico.
    assert [wiring(c) for c in fake.sent("axes")] == ["x a4988 3 4 !2"]
    assert fake.params["machine"] == app.machine.words()
    close(root, app)

    # Older firmware without A2: say so, and keep working.
    fake = FakePico()
    del fake.params["a2"]
    root = new_root()
    app = dashboard.App(root, fake.port)
    pump(root, lambda: "older firmware" in app.log_box.get("1.0", "end") and app.status)
    close(root, app)

    # Disconnect, then reconnect.
    fake = FakePico()
    root, app = open_app(fake)
    app.toggle_connection()
    pump(root, lambda: app.link is None)
    assert fake.commands[-1] == "disable" and app.stop_button.instate(["disabled"])
    app.toggle_connection()
    pump(root, lambda: app.status is not None)
    close(root, app)
    print("dashboard tests passed")


if __name__ == "__main__":
    main()
