#!/usr/bin/env python3
"""Tests the dashboard against a simulated Pico. Never opens a real port."""
import json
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


class FakePico:
    def __init__(self, leftover=b""):
        self.master, slave = pty.openpty()
        tty.setraw(slave)
        self.slave, self.port = slave, os.ttyname(slave)
        self.leftover = leftover  # half-typed command from another program
        self.commands, self.silent, self.reject = [], False, None
        self.params = dict(speed=800.0, accel=1600.0, start=80.0, batch_us=2000, queue_us=20000,
                           limit_us=10.0, a2=0)
        self.enabled = self.moving = self.never_stops = False
        self.position, self.target, self.result = 0, 0, "none"
        threading.Thread(target=self.run, daemon=True).start()

    def out(self, **message):
        os.write(self.master, (json.dumps(message) + "\n").encode())

    def state(self, kind):
        self.out(type=kind, moving=self.moving, enabled=self.enabled, dry=False,
                 position=self.position, position_certain=True,
                 planned_speed=self.params["speed"] if self.moving else 0.0,
                 planned_steps=abs(self.target), emitted_steps=abs(self.target),
                 planned_us=1000000, elapsed_us=1000300,
                 queued_packets=10 if self.moving else 0, result=self.result)

    def finish(self, result):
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

    def handle(self, line):
        if len(line) >= 96:
            return self.out(type="error", message="line too long")
        self.commands.append(line)
        cmd, *args = line.split()
        if cmd == "status":
            return self.state("status")
        if cmd == "set":
            if args[0] == self.reject:
                return self.out(type="error", message="rejected")
            self.params[args[0]] = float(args[1])
        if cmd in ("set", "params"):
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


def open_app(fake):
    root = tk.Tk()
    app = dashboard.App(root, fake.port)
    pump(root, lambda: app.status and app.vars["speed"].get())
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


def main():
    warnings = []
    folder = tempfile.TemporaryDirectory()
    dashboard.CONFIG = Path(folder.name) / "new" / "settings.json"  # not the real one
    dashboard.messagebox.showwarning = lambda *args: warnings.append(args)

    # Batch counts from the C++ planner for the original 25,600-step move.
    original = dict(speed=6000, accel=8000, start=80, queue_us=20000, limit_us=10, a2=0)
    for batch_us, actual in ((2000, 2483), (20000, 250), (83000, 61), (100000, 51)):
        batches, seconds, queued = dashboard.estimate_move(25600, {**original, "batch_us": batch_us})
        assert abs(batches - actual) <= 2 and abs(seconds - 4.9968) < 0.001
        assert queued == (10 if batch_us == 2000 else 4)
    # A2 counts come from the C++ planner too. The estimate can be up to 10% high.
    for steps, speed, accel, limit_us, actual in (
            (25600, 6000, 8000, 2, 928), (25600, 6000, 8000, 10, 627),
            (100000, 50000, 100000, 2, 684), (300000, 150000, 2000000, 25, 289)):
        values = dict(original, speed=speed, accel=accel, batch_us=2000, limit_us=limit_us, a2=1)
        assert actual <= dashboard.estimate_move(steps, values)[0] <= actual * 1.11, values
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
                if c.startswith("set ")]) == 7
    assert fake.params["a2"] == 0
    assert app.forward.instate(["disabled"]) and app.disable_button.instate(["disabled"])
    pump(root, lambda: "10 of 128 batches" in app.queue_label.cget("text")
         and "80 of 1,024 bytes" in app.queue_label.cget("text"))
    assert "batches" in app.estimate.cget("text")
    app.distance.set("bad")
    assert "check" in app.estimate.cget("text")
    app.distance.set("2.5")
    if len(sys.argv) > 1:  # optional screenshot path
        pump(root, lambda: True)
        end = time.monotonic() + 0.7
        pump(root, lambda: time.monotonic() > end)
        subprocess.run(["import", "-window", str(root.winfo_id()), sys.argv[1]], timeout=10)
    fake.finish("complete")
    pump(root, lambda: app.forward.instate(["!disabled"]))

    # A2: only its own setting can be edited, and both are sent with the move.
    assert app.spinboxes["limit_us"].instate(["disabled"])
    before = app.estimate.cget("text")
    app.packing.set("A2 (timing limit)")
    app.vars["limit_us"].set("5")
    assert app.spinboxes["batch_us"].instate(["disabled"])
    assert app.spinboxes["limit_us"].instate(["!disabled"])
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
    fake = FakePico()
    root, app = open_app(fake)
    assert app.steps_per_turn == 800
    assert app.rate_labels["speed"].cget("text") == "800 µsteps/s"
    app.vars["speed"].set("11250")
    assert app.read_settings()["speed"] == 150000
    app.vars["speed"].set("60")
    app.unit.set("microsteps")
    app.distance.set("400")
    app.microstep_choice.set("1/16")
    app.microstep_box.event_generate("<<ComboboxSelected>>")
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
        assert "2,812.5 at 1/16" in str(error), error
    app.vars["speed"].set("60")
    app.enable()
    pump(root, lambda: app.status["enabled"] and app.microstep_box.instate(["disabled"]))
    app.microstep_choice.set("1/2")
    app.change_microsteps()
    assert app.microsteps == 16 and app.microstep_choice.get() == "1/16"
    app.unit.set("turns")
    app.distance.set("1")
    app.start_move(1)
    pump(root, lambda: app.status["moving"])
    assert fake.sent("move") == ["move 3200"]
    close(root, app)
    root, app = open_app(fake)
    assert app.microsteps == 16 and app.vars["speed"].get() == "60"
    close(root, app)
    for text in ("broken", "[]", '{"microsteps": 5}'):
        dashboard.CONFIG.write_text(text)
        assert app._load_microsteps() == 4

    # Older firmware without A2: say so, and keep working.
    fake = FakePico()
    del fake.params["a2"]
    root = tk.Tk()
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
