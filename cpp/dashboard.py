#!/usr/bin/env python3
"""Stepper dashboard.  Usage: python3 dashboard.py [--port /dev/ttyACM0] [--scale 1.5]"""
import argparse
import json
import math
import os
import queue
import threading
import time
import tkinter as tk
from collections import deque
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

import serial
from serial.tools import list_ports

import gcode

FULL_STEPS_PER_TURN = 200
MICROSTEPS = {"Full step": 1, "1/2": 2, "1/4": 4, "1/8": 8, "1/16": 16, "1/32": 32}
# The Pico loads only the chosen driver's PIO programs. The bipolar 28BYJ-48 (centre tap
# cut) runs on the A4988, so to the Pico it is the A4988; only steps per turn differ.
DRIVERS = {"A4988 (STEP/DIR)": "a4988", "28BYJ-48 + ULN2003": "uln2003",
           "28BYJ-48 bipolar + A4988": "byj_a4988"}
# Our 28BYJ-48s: 32 steps x an exact 64:1 gearbox. Some batches are 63.68:1 (2,037.9).
BYJ_FULL_STEPS_PER_TURN = 2048
COIL_MODES = {"Full step": 1, "Half step": 2}
# X/Y mode: for now X is the 28BYJ-48 on the ULN2003 (GP6-GP9) and Y is on the A4988
# (GP2-GP4), because those are the pins each driver uses. A config file could change that.
Y_DRIVERS = {"None (one motor)": None, "28BYJ-48 bipolar + A4988": "byj_a4988",
             "A4988 (STEP/DIR)": "a4988"}
CORNER_MM_S = 5  # X/Y G-code: speed through a 90 degree corner, as Klipper's default
CONFIG = Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config") / "stepper-dashboard.json"
MAX_MOVE = 1_000_000_000
POLL_MS = 150
RUN_POLL_MS = 30     # faster while G-code runs, to keep the Pico's move queue full
REPLY_TIMEOUT = 2.0
BRAKE_TIMEOUT = 5.0  # on exit: abort if a normal stop takes longer than this

# name, label, min, max, spinbox increment. The limits are the firmware's, so for
# RPM_SETTINGS they are in microsteps/s. The boxes and increments use RPM and RPM/s.
SETTINGS = [
    ("speed", "Speed (RPM)", 1, 150000, 50),
    ("accel", "Acceleration (RPM/s)", 1, 2000000, 100),
    ("start", "Start/end speed (RPM)", 1, 5000, 1),
    ("limit_us", "Timing limit (µs)", 1, 25, 1),
]
# Always A2 packing, with 20 ms planned ahead. Stop takes back what hasn't been sent, so a
# longer queue hardly changes how soon it brakes. Normal packing is still in the firmware.
FIXED_SETTINGS = {"a2": 1, "queue_us": 20000}
# G-code limits, in real units, so they don't depend on microstepping.
GCODE_SETTINGS = [
    ("max_rpm", "Max speed (RPM)", 900),
    ("max_rpm_s", "Max acceleration (RPM/s)", 1200),
    ("mm_per_turn", "mm per turn (motor)", 30),
    ("y_max_rpm", "Y max speed (RPM)", 50),      # X/Y mode only
    ("y_mm_per_turn", "Y mm per turn", 30),      # X/Y mode only
]
Y_GCODE_SETTINGS = ("y_max_rpm", "y_mm_per_turn")
X_LABELS = {"max_rpm": "X max speed (RPM)", "mm_per_turn": "X mm per turn",
            "max_rpm_s": "Max acceleration (RPM/s, both)"}
MAX_LINE = 90      # older firmware's limit for a command is just over this
MAX_XY_LINE = 200  # X/Y firmware takes up to 255
RPM_SETTINGS = {"speed": "µsteps/s", "accel": "µsteps/s²", "start": "µsteps/s"}

# These match the firmware (pio_batch_stepper.hpp).
BATCH_BYTES = 8     # two 32-bit words
RING_BATCHES = 128  # this memory is always reserved, whatever the move
MIN_QUEUED = 4
# What Stop needs to take packets back. Always reserved too.
REWIND_A2 = 40 * RING_BATCHES
REWIND_JOINED = 112 * RING_BATCHES
A2_MAX_BATCH = 0.010  # seconds


def estimate_move(steps, values):
    """Estimate (batches, seconds, batches queued at full speed) for a ramped move.

    A batch lasts about batch_us, but always holds at least one whole step. The
    queue is refilled as the move runs, so its size does not depend on distance. Ramps can briefly queue more.
    """
    a2 = values["a2"] == 1
    batch = A2_MAX_BATCH if a2 else int(values["batch_us"]) / 1e6
    accel = values["accel"]
    start = min(values["start"], values["speed"])
    # Short moves turn around before reaching full speed.
    peak = min(values["speed"], math.sqrt(start * start + accel * steps))
    ramp_steps = (peak * peak - start * start) / (2 * accel)
    cruise_steps = max(0.0, steps - 2 * ramp_steps)
    seconds = 2 * (peak - start) / accel + cruise_steps / peak

    if a2:
        # A batch has one speed, so on a ramp it lasts until the steps are off by the
        # limit (or half a step gap). This is accurate to about 10%.
        slices = 200
        ramp_batches = 0.0
        for i in range(slices):
            speed = start + (i + 0.5) * (peak - start) / slices
            error = min(values["limit_us"] / 1e6, 0.5 / speed)
            length = min(batch, math.sqrt(8 * error * speed / accel))
            ramp_batches += min(speed, 1 / length) * (peak - start) / slices / accel
    else:
        # Below this speed, rounding leaves one step in each batch.
        single = min(peak, max(start, 1.5 / batch))
        ramp_batches = ((single * single - start * start) / (2 * accel)
                        + (peak - single) / accel / batch)
    cruise_size = max(1, math.floor(peak * batch + 0.5))
    batches = math.ceil(2 * ramp_batches + cruise_steps / cruise_size - 1e-9)
    batches = min(steps, max(1, batches))

    batch_seconds = cruise_size / peak  # at full speed
    queued = max(MIN_QUEUED, math.ceil(int(values["queue_us"]) / 1e6 / batch_seconds - 1e-9))
    return batches, seconds, min(queued, RING_BATCHES, batches)


def format_bytes(count):
    for unit in ("bytes", "KB", "MB"):
        if count < 1024:
            return f"{count:,.0f} {unit}" if unit == "bytes" else f"{count:,.1f} {unit}"
        count /= 1024
    return f"{count:,.1f} GB"


class Link:
    """Serial connection. A thread reads lines; everything else is UI-thread only."""

    def __init__(self, port):
        # exclusive: refuse to share the port with another program
        self.serial = serial.Serial(port, 115200, timeout=0.1, write_timeout=1, exclusive=True)
        self.incoming = queue.Queue()
        self.pending = deque()  # (command, callback, time sent), in reply order
        self.synced = False
        self.opened = time.monotonic()
        self.closing = False
        threading.Thread(target=self._read, daemon=True).start()
        # Another program may have left a half-typed command on the Pico, and a
        # plain newline would run it. An over-long line is always rejected, and
        # its error reply marks where our own replies begin.
        self.serial.write(b"#" * 300 + b"\n")  # the firmware takes up to 255

    def _read(self):
        buffer = b""
        try:
            while not self.closing:
                buffer += self.serial.read(self.serial.in_waiting or 1)
                *lines, buffer = buffer.split(b"\n")
                for line in lines:
                    try:
                        message = json.loads(line)
                    except ValueError:
                        continue  # partial line from before we connected
                    if isinstance(message, dict):
                        self.incoming.put(message)
        except Exception as error:  # unplugged, or closed during a read
            if not self.closing:
                self.incoming.put({"type": "lost", "message": str(error)})

    def send(self, command, callback=None):
        self.serial.write((command + "\n").encode())
        self.pending.append((command, callback, time.monotonic()))

    def timed_out(self):
        since = self.pending[0][2] if self.pending else None if self.synced else self.opened
        return since is not None and time.monotonic() - since > REPLY_TIMEOUT

    def close(self):
        self.closing = True
        try:
            self.serial.close()
        except (OSError, serial.SerialException):
            pass


class GcodeRun:
    """A running program. Stop, Abort, errors and disconnects all end it."""

    def __init__(self, program, accel, test, xy=False):
        self.program, self.accel, self.test, self.xy = program, accel, test, xy
        self.weight = 1.0        # X/Y: X microsteps per Y microstep
        self.state = "settings"  # then "moving" and "pausing", for each job
        self.stopping = False    # once true, never send another move
        self.job = 0
        self.sent = 0            # moves in this job
        self.ended = False       # "join end" has been sent
        self.free = 0            # room in the Pico's queue when it last replied
        self.unanswered = 0      # moves it hasn't replied about since
        self.timer = None        # for a pause

    def next_line(self):
        """The next moves as one command, or None. Never more than the Pico has room for."""
        moves = self.program.jobs[self.job].moves
        line, count = "j", 0
        while (self.sent + count < len(moves) and count < (8 if self.xy else 16)
               and count < self.free - self.unanswered):
            *steps, speed = moves[self.sent + count]
            more = f"{line} {' '.join(map(str, steps))} {speed:.7g}"
            if len(more) > (MAX_XY_LINE if self.xy else MAX_LINE):
                break
            line, count = more, count + 1
        self.sent += count
        self.unanswered += count
        return (line, count) if count else None


class App:
    def __init__(self, root, port=None):
        self.root = root
        self.fixed_port = port
        self.link = None
        self.status = None
        self.move_token = None   # identifies the move waiting for its settings
        self.gcode_run = None    # a GcodeRun while a program is running
        self.dry_by_us = False   # we turned dry run on, so turn it off again
        self.shutdown = None     # {"then": function, "started": time} while closing
        self.last_poll = 0.0
        self.vars = {name: tk.StringVar() for name, *_ in SETTINGS}
        self.driver = self._load_driver()
        self.microsteps = self._load_microsteps()
        self.y_driver = self._load_y_driver()
        self.y_microsteps = self._load_a4988_microsteps()
        saved = self._load_config().get("gcode")
        saved = saved if isinstance(saved, dict) else {}
        try:  # older settings were in mm/s and mm/s²
            if "max_rpm" not in saved:
                saved["max_rpm"] = saved["max_speed"] * 60 / saved["mm_per_turn"]
                saved["max_rpm_s"] = saved["max_accel"] * 60 / saved["mm_per_turn"]
        except (KeyError, TypeError, ZeroDivisionError):
            pass
        self.gcode_vars = {}
        for name, _label, default in GCODE_SETTINGS:
            value = saved.get(name)
            good = type(value) in (int, float) and math.isfinite(value) and value > 0
            self.gcode_vars[name] = tk.StringVar(value=f"{value if good else default:.10g}")
        self.cores = tk.StringVar(value="2" if saved.get("cores") == 2 else "1")
        self.x_only = tk.BooleanVar(value=False)
        self.test_run = tk.BooleanVar(value=False)
        self.microstep_choice = tk.StringVar(value=self._microstep_name())
        self.driver_choice = tk.StringVar(value=self._driver_name())
        self.y_driver_choice = tk.StringVar(
            value=next(name for name, value in Y_DRIVERS.items() if value == self.y_driver))
        self.y_microstep_choice = tk.StringVar(
            value=next(name for name, value in MICROSTEPS.items() if value == self.y_microsteps))
        self.move_axis = tk.StringVar(value="X")
        self._build()
        # Keep this size: otherwise Tk resizes the window to fit every change of text.
        # Rows with weight (the log and the G-code editor) take up any difference.
        root.update_idletasks()
        root.geometry(f"{root.winfo_reqwidth()}x{root.winfo_reqheight()}")
        root.protocol("WM_DELETE_WINDOW", lambda: self.begin_shutdown(root.destroy))
        root.bind("<Escape>", lambda _event: self.abort())
        self._refresh()
        self._tick()
        self.connect()

    # ---- microstepping: must match the driver's switches, which software can't set ----
    # On a ULN2003 it is half or full step instead, which the Pico sets.

    @property
    def uln(self):
        return self.driver == "uln2003"

    @property
    def byj(self):
        return self.driver in ("uln2003", "byj_a4988")

    @property
    def steps_per_turn(self):
        return (BYJ_FULL_STEPS_PER_TURN if self.byj else FULL_STEPS_PER_TURN) * self.microsteps

    @property
    def step_options(self):
        return COIL_MODES if self.uln else MICROSTEPS

    @property
    def xy(self):
        return self.y_driver is not None

    @property
    def y_steps_per_turn(self):
        return (BYJ_FULL_STEPS_PER_TURN if self.y_driver == "byj_a4988"
                else FULL_STEPS_PER_TURN) * self.y_microsteps

    def axis_steps_per_turn(self, axis):
        return self.y_steps_per_turn if axis == "Y" else self.steps_per_turn

    def driver_command(self):
        if self.xy:
            return f"xy on {'half' if self.microsteps == 2 else 'full'}"
        if self.uln:
            return f"driver uln2003 {'half' if self.microsteps == 2 else 'full'}"
        return "driver a4988"

    def to_pico(self, name, value):
        return value * self.steps_per_turn / 60 if name in RPM_SETTINGS else value

    def from_pico(self, name, value):
        return value * 60 / self.steps_per_turn if name in RPM_SETTINGS else value

    def _microstep_name(self):
        return next(name for name, value in self.step_options.items() if value == self.microsteps)

    def _driver_name(self):
        return next(name for name, value in DRIVERS.items() if value == self.driver)

    def _load_driver(self):
        value = self._load_config().get("driver")
        return value if value in DRIVERS.values() else "a4988"

    def _load_y_driver(self):
        value = self._load_config().get("y_driver")
        # X/Y needs X on the ULN2003 for now
        return value if value in Y_DRIVERS.values() and self.driver == "uln2003" else None

    def _load_a4988_microsteps(self):
        value = self._load_config().get("microsteps")
        return value if type(value) is int and value in MICROSTEPS.values() else 4

    def _load_config(self):
        try:
            config = json.loads(CONFIG.read_text())
        except (OSError, ValueError):
            return {}
        return config if isinstance(config, dict) else {}

    def _load_microsteps(self):
        if self.uln:
            value = self._load_config().get("coil_steps")
            return value if type(value) is int and value in COIL_MODES.values() else 2
        return self._load_a4988_microsteps()

    def _save_config(self):
        config = self._load_config()
        config["driver"] = self.driver
        config["coil_steps" if self.uln else "microsteps"] = self.microsteps
        config["y_driver"] = self.y_driver
        if self.xy:
            config["microsteps"] = self.y_microsteps
        try:
            limits = self.read_limits()
            config["gcode"] = {**{name: limits[name] for name, *_ in GCODE_SETTINGS},
                               "cores": int(self.cores.get())}
        except ValueError:
            pass  # keep the last good ones
        try:
            CONFIG.parent.mkdir(parents=True, exist_ok=True)
            CONFIG.write_text(json.dumps(config) + "\n")
        except OSError as error:
            self.log(f"Could not save the settings: {error}")

    def change_microsteps(self):
        new = self.step_options[self.microstep_choice.get()]
        if new == self.microsteps:
            return
        if not self.microstep_box.instate(["!disabled"]):
            self.microstep_choice.set(self._microstep_name())
            return
        old = self.steps_per_turn
        self.microsteps = new
        if self.uln:
            self.send(self.driver_command())
            self.log(f"Now {self._microstep_name().lower()} ({self.steps_per_turn:,.6g} per "
                     "turn). RPM and RPM/s are unchanged. Click Zero position, because the "
                     "old count used the old setting.")
        else:
            self.log(f"Microstepping is now {self._microstep_name()} ({self.steps_per_turn:,} "
                     "per turn). RPM and RPM/s are unchanged. The switches must match. "
                     "Click Zero position, because the old count used the old setting.")
        self._steps_per_turn_changed(old)

    def change_driver(self):
        new = DRIVERS[self.driver_choice.get()]
        if new == self.driver:
            return
        if not self.driver_box.instate(["!disabled"]):
            self.driver_choice.set(self._driver_name())
            return
        if self.xy:
            self.driver_choice.set(self._driver_name())
            self.log("X/Y mode needs X on the 28BYJ-48 + ULN2003 for now. Set Y driver to "
                     "None first.")
            return
        old = self.steps_per_turn
        self._save_config()  # keeps this driver's stepping
        self.driver = new
        self.microsteps = self._load_microsteps()
        self.microstep_box.configure(values=list(self.step_options))
        self.microstep_choice.set(self._microstep_name())
        self.microstep_label.configure(text=self._step_label())
        self.send(self.driver_command())
        if self.driver == "byj_a4988":
            self.log(f"Driver: bipolar 28BYJ-48 (centre tap cut) on the A4988, "
                     f"{self._microstep_name()} microstepping ({self.steps_per_turn:,} per turn). "
                     "Set the current limit to about 100-150 mA. Click Zero position.")
        elif self.uln:
            stepping = self._microstep_name().lower()
            self.log(f"Driver: 28BYJ-48 on a ULN2003, IN1-IN4 on GP6-GP9, {stepping} "
                     f"({self.steps_per_turn:,.6g} per turn). The A4988 programs are "
                     "unloaded, and EN stays off. Ours ran at 25 RPM, but not faster. "
                     "Click Zero position.")
        else:
            self.log(f"Driver: A4988 (STEP/DIR), {self._microstep_name()} microstepping "
                     f"({self.steps_per_turn:,} per turn). Click Zero position.")
        self._steps_per_turn_changed(old)

    def change_y_driver(self):
        new = Y_DRIVERS[self.y_driver_choice.get()]
        name = next(n for n, v in Y_DRIVERS.items() if v == self.y_driver)
        if new == self.y_driver:
            return
        if not self.y_driver_box.instate(["!disabled"]):
            self.y_driver_choice.set(name)
            return
        if new and self.driver != "uln2003":
            self.y_driver_choice.set(name)
            self.log("X/Y mode needs X on the 28BYJ-48 + ULN2003 for now, because Y uses the "
                     "A4988's pins. Choose that X driver first.")
            return
        self.y_driver = new
        if new is None:
            self.send("xy off")
            self.send(self.driver_command())
            self.log("One motor again: the 28BYJ-48 on the ULN2003.")
        else:
            self.send(self.driver_command())
            self.log(f"X/Y mode: X is the 28BYJ-48 on the ULN2003 (GP6-GP9, "
                     f"{self.steps_per_turn:,} per turn). Y is the {self.y_driver_choice.get()} "
                     f"(GP2-GP4, {self.y_microstep_choice.get()} microstepping, "
                     f"{self.y_steps_per_turn:,} per turn). Click Zero position.")
        self._show_axes()
        self._steps_per_turn_changed(self.steps_per_turn)

    def change_y_microsteps(self):
        new = MICROSTEPS[self.y_microstep_choice.get()]
        if new == self.y_microsteps:
            return
        if not self.y_microstep_box.instate(["!disabled"]):
            self.y_microstep_choice.set(
                next(n for n, v in MICROSTEPS.items() if v == self.y_microsteps))
            return
        self.y_microsteps = new
        self.log(f"Y microstepping is now {self.y_microstep_choice.get()} "
                 f"({self.y_steps_per_turn:,} per turn). The switches must match. Click Zero "
                 "position, because the old count used the old setting.")
        self._steps_per_turn_changed(self.steps_per_turn)

    def _show_axes(self):
        """Shows the Y rows only in X/Y mode, and names X when there are two."""
        for widget in self.y_widgets:
            if self.xy:
                widget.grid()
            else:
                widget.grid_remove()
        self.driver_label.configure(text="X driver" if self.xy else "Driver")
        self.axis_label.configure(text="Axis" if self.xy else "")
        for name, label, _default in GCODE_SETTINGS:
            self.gcode_labels[name].configure(text=X_LABELS.get(name, label) if self.xy else label)
            if name in Y_GCODE_SETTINGS:
                for widget in (self.gcode_labels[name], self.gcode_boxes[name], self.gcode_rates[name]):
                    if self.xy:
                        widget.grid()
                    else:
                        widget.grid_remove()
        self.gcode_panel.configure(text="G-code (X and Y)" if self.xy else "G-code (X axis)")
        self.x_only_box.configure(text=("X/Y only: skip other axes, M codes and $ commands" if self.xy
                                        else "X only: skip other axes, M codes and $ commands"))

    def _step_label(self):
        return "Stepping" if self.uln else "Microstepping (must match the switches)"

    def _steps_per_turn_changed(self, old):
        # RPM and turns stay as they are. Only a distance in microsteps must change.
        if self.unit.get() == "microsteps":
            try:
                self.distance.set(f"{float(self.distance.get()) * self.steps_per_turn / old:.10g}")
            except ValueError:
                pass  # blank or invalid: checked when a move starts
        self._save_config()
        # Update the Pico too, so reopening the dashboard loads the new values.
        for name in RPM_SETTINGS:
            try:
                value = self.to_pico(name, float(self.vars[name].get()))
            except ValueError:
                continue
            self.send(f"set {name} {value:.10g}", quiet=True)
        try:
            self.read_settings()
        except ValueError as error:  # e.g. this RPM now needs too many microsteps/s
            self.log(str(error))
        self._show_limits()
        self._show_step_rates()
        self._show_estimate()
        self._show_gcode_limits()
        self._refresh()

    # ---- layout ----

    def _build(self):
        self.root.title("Stepper dashboard")
        style = ttk.Style()
        style.theme_use("clam")
        style.configure("TButton", padding=6)
        style.configure("Big.TLabel", font=("TkDefaultFont", 20, "bold"))
        style.configure("Abort.TButton", background="#b3261e", foreground="white",
                        font=("TkDefaultFont", 11, "bold"))
        style.map("Abort.TButton",
                  background=[("disabled", "#c9a5a2"), ("active", "#8c1d18")],
                  foreground=[("disabled", "#eeeeee")])

        outer = ttk.Frame(self.root, padding=14)
        outer.grid(sticky="nsew")
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(0, weight=1)
        outer.columnconfigure((0, 1), weight=1)
        outer.rowconfigure(0, weight=1)
        main = ttk.Frame(outer)
        main.grid(row=0, column=0, sticky="nsew")
        main.columnconfigure(0, weight=1)
        main.rowconfigure(5, weight=1)

        def button(parent, text, command, **options):
            # takefocus=False: the space bar can never press a button by accident
            return ttk.Button(parent, text=text, command=command, takefocus=False, **options)

        top = ttk.Frame(main)
        top.grid(sticky="ew")
        top.columnconfigure(0, weight=1)
        self.connection = ttk.Label(top, text="Not connected")
        self.connection.grid(row=0, column=0, sticky="w")
        self.connect_button = button(top, "Connect", self.toggle_connection)
        self.connect_button.grid(row=0, column=1)

        live = ttk.LabelFrame(main, text="Live", padding=10)
        live.grid(sticky="ew", pady=8)
        live.columnconfigure((0, 1), weight=1, uniform="live")
        # Fixed widths, so changing numbers never resize the window.
        self.position_title = ttk.Label(live, text="Position (microsteps)")
        self.position_title.grid(row=0, column=0, sticky="w")
        self.speed_title = ttk.Label(live, text="Planned speed (RPM)")
        self.speed_title.grid(row=0, column=1, sticky="w")
        self.position = ttk.Label(live, style="Big.TLabel", width=12)
        self.position.grid(row=1, column=0, sticky="w")
        self.speed = ttk.Label(live, style="Big.TLabel", width=12)
        self.speed.grid(row=1, column=1, sticky="w")
        self.turns = ttk.Label(live, width=30)
        self.turns.grid(row=2, column=0, sticky="w")
        self.step_rate = ttk.Label(live, width=30)
        self.step_rate.grid(row=2, column=1, sticky="w")
        self.state = ttk.Label(live, width=62)
        self.state.grid(row=3, column=0, columnspan=2, sticky="w", pady=(8, 0))
        self.queue_label = ttk.Label(live, width=62)
        self.queue_label.grid(row=4, column=0, columnspan=2, sticky="w")

        settings = ttk.LabelFrame(main, text="Settings (sent when you start a move)", padding=10)
        settings.grid(sticky="ew")
        settings.columnconfigure(0, weight=1)
        self.spinboxes, self.rate_labels = {}, {}
        for row, (name, label, _low, _high, step) in enumerate(SETTINGS):
            ttk.Label(settings, text=label).grid(row=row, column=0, sticky="w", pady=2)
            self.spinboxes[name] = ttk.Spinbox(settings, increment=step, width=11,
                                               textvariable=self.vars[name])
            self.spinboxes[name].grid(row=row, column=1, padx=8)
            if name in RPM_SETTINGS:
                self.rate_labels[name] = ttk.Label(settings, width=19)
                self.rate_labels[name].grid(row=row, column=2, sticky="w")
                self.vars[name].trace_add("write", lambda *_: self._show_step_rates())
        self._show_limits()
        row = len(SETTINGS)
        self.driver_label = ttk.Label(settings, text="Driver")
        self.driver_label.grid(row=row, column=0, sticky="w", pady=2)
        self.driver_box = ttk.Combobox(settings, textvariable=self.driver_choice,
                                       values=list(DRIVERS), state="readonly", width=20)
        self.driver_box.grid(row=row, column=1, columnspan=2, padx=8, sticky="w")
        self.driver_box.bind("<<ComboboxSelected>>", lambda _event: self.change_driver())
        row += 1
        self.microstep_label = ttk.Label(settings, text=self._step_label())
        self.microstep_label.grid(row=row, column=0, sticky="w", pady=2)
        self.microstep_box = ttk.Combobox(settings, textvariable=self.microstep_choice,
                                          values=list(self.step_options), state="readonly",
                                          width=10)
        self.microstep_box.grid(row=row, column=1, padx=8)
        self.microstep_box.bind("<<ComboboxSelected>>", lambda _event: self.change_microsteps())
        self.turn_label = ttk.Label(settings, width=14)
        self.turn_label.grid(row=row, column=2, sticky="w")
        row += 1
        ttk.Label(settings, text="Y driver").grid(row=row, column=0, sticky="w", pady=2)
        self.y_driver_box = ttk.Combobox(settings, textvariable=self.y_driver_choice,
                                         values=list(Y_DRIVERS), state="readonly", width=20)
        self.y_driver_box.grid(row=row, column=1, columnspan=2, padx=8, sticky="w")
        self.y_driver_box.bind("<<ComboboxSelected>>", lambda _event: self.change_y_driver())
        row += 1
        y_label = ttk.Label(settings, text="Y microstepping (must match the switches)")
        y_label.grid(row=row, column=0, sticky="w", pady=2)
        self.y_microstep_box = ttk.Combobox(settings, textvariable=self.y_microstep_choice,
                                            values=list(MICROSTEPS), state="readonly", width=10)
        self.y_microstep_box.grid(row=row, column=1, padx=8)
        self.y_microstep_box.bind("<<ComboboxSelected>>", lambda _event: self.change_y_microsteps())
        self.y_turn_label = ttk.Label(settings, width=14)
        self.y_turn_label.grid(row=row, column=2, sticky="w")
        self.y_widgets = [y_label, self.y_microstep_box, self.y_turn_label]

        move = ttk.LabelFrame(main, text="Move", padding=10)
        move.grid(sticky="ew", pady=8)
        move.columnconfigure((0, 1), weight=1, uniform="move")
        distance = ttk.Frame(move)
        distance.grid(row=0, column=0, columnspan=2, sticky="w", pady=(0, 8))
        self.distance = tk.StringVar(value="1")
        self.unit = tk.StringVar(value="turns")
        ttk.Label(distance, text="Distance").grid(row=0, column=0)
        ttk.Entry(distance, textvariable=self.distance, width=12).grid(row=0, column=1, padx=8)
        ttk.Combobox(distance, textvariable=self.unit, values=("turns", "microsteps"),
                     state="readonly", width=12).grid(row=0, column=2)
        self.axis_label = ttk.Label(distance)
        self.axis_label.grid(row=0, column=4, padx=(12, 4))
        axis_box = ttk.Combobox(distance, textvariable=self.move_axis, values=("X", "Y"),
                                state="readonly", width=3)
        axis_box.grid(row=0, column=5)
        self.y_widgets.append(axis_box)
        self.estimate = ttk.Label(distance, justify="left")
        distance.columnconfigure(3, weight=1)  # takes the extra width
        self.estimate.grid(row=1, column=0, columnspan=4, sticky="w", pady=(8, 0))
        for var in (*self.vars.values(), self.distance, self.unit):
            var.trace_add("write", lambda *_: self._show_estimate())
        self.back = button(move, "◀ Back", lambda: self.start_move(-1))
        self.back.grid(row=1, column=0, sticky="ew", padx=(0, 4))
        self.forward = button(move, "Forward ▶", lambda: self.start_move(1))
        self.forward.grid(row=1, column=1, sticky="ew", padx=(4, 0))
        self.stop_button = button(move, "Stop (slow down)", self.stop)
        self.stop_button.grid(row=2, column=0, sticky="ew", padx=(0, 4), pady=(8, 0))
        self.abort_button = button(move, "ABORT (Esc)", self.abort, style="Abort.TButton")
        self.abort_button.grid(row=2, column=1, sticky="ew", padx=(4, 0), pady=(8, 0))

        bottom = ttk.Frame(main)
        bottom.grid(sticky="nsew")
        bottom.columnconfigure((0, 1, 2), weight=1, uniform="bottom")
        self.enable_button = button(bottom, "Enable driver", self.enable)
        self.disable_button = button(bottom, "Disable driver", lambda: self.send("disable"))
        self.zero_button = button(bottom, "Zero position", lambda: self.send("zero"))
        for column, widget in enumerate((self.enable_button, self.disable_button, self.zero_button)):
            widget.grid(row=0, column=column, sticky="ew", padx=2)

        self.log_box = tk.Text(main, height=7, width=60, state="disabled", wrap="word",
                               takefocus=False, font="TkFixedFont")
        self.log_box.grid(row=5, sticky="nsew", pady=(10, 0))
        ttk.Label(main, text="Closing this window stops the motor and turns the driver off.",
                  wraplength=480).grid(sticky="w", pady=(8, 0))

        panel = self.gcode_panel = ttk.LabelFrame(outer, text="G-code (X axis)", padding=10)
        panel.grid(row=0, column=1, sticky="nsew", padx=(14, 0))
        self._build_gcode(panel, button)
        self._show_axes()

    def _build_gcode(self, panel, button):
        panel.columnconfigure(0, weight=1)
        panel.rowconfigure(1, weight=1)
        limits = ttk.Frame(panel)
        limits.grid(row=0, sticky="ew")
        limits.columnconfigure(2, weight=1)
        self.gcode_rates, self.gcode_labels, self.gcode_boxes = {}, {}, {}
        for row, (name, label, _default) in enumerate(GCODE_SETTINGS):
            self.gcode_labels[name] = ttk.Label(limits, text=label)
            self.gcode_labels[name].grid(row=row, column=0, sticky="w", pady=2)
            box = self.gcode_boxes[name] = ttk.Entry(limits, textvariable=self.gcode_vars[name], width=11)
            box.grid(row=row, column=1, padx=8)
            box.bind("<FocusOut>", lambda _event: self._save_config())
            self.gcode_rates[name] = ttk.Label(limits)
            self.gcode_rates[name].grid(row=row, column=2, sticky="w")
            self.gcode_vars[name].trace_add("write", lambda *_: self._show_gcode_limits())
        self._show_gcode_limits()
        row = len(GCODE_SETTINGS)
        ttk.Label(limits, text="Pico cores to use").grid(row=row, column=0, sticky="w", pady=2)
        cores = ttk.Combobox(limits, textvariable=self.cores, values=("1", "2"),
                             state="readonly", width=10)
        cores.grid(row=row, column=1, padx=8)
        cores.bind("<<ComboboxSelected>>", lambda _event: self._save_config())

        editor = ttk.Frame(panel)
        editor.grid(row=1, sticky="nsew", pady=8)
        editor.columnconfigure(0, weight=1)
        editor.rowconfigure(0, weight=1)
        self.gcode_text = tk.Text(editor, width=46, height=8, undo=True, wrap="none",
                                  font="TkFixedFont")
        self.gcode_text.grid(sticky="nsew")
        scroll = ttk.Scrollbar(editor, command=self.gcode_text.yview)
        scroll.grid(row=0, column=1, sticky="ns")
        self.gcode_text.configure(yscrollcommand=scroll.set)
        self.gcode_text.insert("1.0", "; One turn there and back, starting from X0\n"
                                      "G1 X30 F1000\nG4 P500\nG1 X0\n")

        self.x_only_box = ttk.Checkbutton(panel, text="X only: skip other axes, M codes and $ commands",
                                          variable=self.x_only, takefocus=False)
        self.x_only_box.grid(row=2, sticky="w")
        ttk.Checkbutton(panel, text="Test run: send pulses with the driver off (the motor "
                        "won't move)", variable=self.test_run, takefocus=False,
                        command=self._refresh).grid(row=3, sticky="w")
        row = ttk.Frame(panel)
        row.grid(row=4, sticky="ew", pady=8)
        row.columnconfigure((0, 1, 2), weight=1, uniform="gcode")
        self.run_button = button(row, "Run", self.run_gcode)
        for column, widget in enumerate((button(row, "Open file…", self.open_gcode),
                                         button(row, "Check", self.check_gcode),
                                         self.run_button)):
            widget.grid(row=0, column=column, sticky="ew", padx=2)
        self.gcode_result = ttk.Label(panel, justify="left", wraplength=420)
        self.gcode_result.grid(row=5, sticky="w")
        self.gcode_progress = ttk.Label(panel, justify="left", wraplength=420)
        self.gcode_progress.grid(row=6, sticky="w")

    def log(self, text):
        self.log_box.configure(state="normal")
        self.log_box.insert("end", f"{time.strftime('%H:%M:%S')}  {text}\n")
        if int(self.log_box.index("end-1c").split(".")[0]) > 300:
            self.log_box.delete("1.0", "100.0")
        self.log_box.configure(state="disabled")
        self.log_box.see("end")

    def _show_limits(self):
        # The arrows use whole numbers. Fractions can still be typed.
        for name, _label, low, high, _step in SETTINGS:
            self.spinboxes[name].configure(from_=math.ceil(self.from_pico(name, low)),
                                           to=math.floor(self.from_pico(name, high)))

    def _show_step_rates(self):
        for name, label in self.rate_labels.items():
            try:
                rate = self.to_pico(name, float(self.vars[name].get()))
                label.configure(text=f"{rate:,.0f} {RPM_SETTINGS[name]}")
            except ValueError:
                label.configure(text="")

    def _show_estimate(self):
        try:
            values, steps = self.read_inputs(1)
        except ValueError:
            self.estimate.configure(text="Estimate: check the settings and distance\n\n\n")
            return
        batches, seconds, queued = estimate_move(steps, values)
        self.estimate.configure(text=(
            f"Estimate: about {batches:,} batches, {seconds:,.2f} s\n"
            f"Queue memory at full speed: about {format_bytes(queued * BATCH_BYTES)} ({queued} batches)\n"
            f"Total sent through the queue: about {format_bytes(batches * BATCH_BYTES)}\n"
            f"Always reserved so Stop can undo: {format_bytes(REWIND_A2)} (single moves), "
            f"{format_bytes(REWIND_JOINED)} (G-code)"))

    def _refresh(self):
        s = self.status
        ready = bool(self.link and self.link.synced and s and not self.shutdown)
        idle = (ready and not s["moving"] and self.move_token is None
                and self.gcode_run is None)

        def allow(widget, allowed):
            widget.state(["!disabled" if allowed else "disabled"])

        allow(self.connect_button, not self.shutdown)
        self.connect_button.configure(text="Disconnect" if self.link else "Connect")
        allow(self.enable_button, idle and not s["enabled"])
        allow(self.disable_button, idle and s["enabled"])
        allow(self.zero_button, idle)
        # Switches should only be changed with the driver off.
        allow(self.microstep_box, idle and not s["enabled"])
        allow(self.driver_box, idle and not s["enabled"])
        allow(self.y_driver_box, idle and not s["enabled"])
        allow(self.y_microstep_box, idle and not s["enabled"])
        self.turn_label.configure(text=f"{self.steps_per_turn:,.6g}/turn")
        self.y_turn_label.configure(text=f"{self.y_steps_per_turn:,.6g}/turn")
        allow(self.back, idle and s["enabled"])
        allow(self.forward, idle and s["enabled"])
        # A test run needs the driver off, and a real one needs it on.
        allow(self.run_button, idle and s["enabled"] != self.test_run.get())
        # Stop and Abort stay usable whenever there is a connection.
        allow(self.stop_button, bool(self.link))
        allow(self.abort_button, bool(self.link))

        if not s:
            for label in (self.position, self.speed):
                label.configure(text="–")
            for label in (self.turns, self.step_rate, self.state, self.queue_label):
                label.configure(text="")
            return
        turns = s["position"] / self.steps_per_turn
        try:
            mm = f"   •   X{turns * float(self.gcode_vars['mm_per_turn'].get()):,.3f} mm"
        except ValueError:
            mm = ""
        if s.get("axes") == "xy" and "position_y" in s:
            y_turns = s["position_y"] / self.y_steps_per_turn
            try:
                y_mm = f"   •   Y{y_turns * float(self.gcode_vars['y_mm_per_turn'].get()):,.3f} mm"
            except ValueError:
                y_mm = ""
            self.position_title.configure(text="X position (microsteps)")
            self.speed_title.configure(text="Y position (microsteps)")
            self.position.configure(text=f"{s['position']:,}")
            self.speed.configure(text=f"{s['position_y']:,}")
            self.turns.configure(text=f"{turns:,.3f} turns{mm}")
            self.step_rate.configure(text=f"{y_turns:,.3f} turns{y_mm}")
            self.queue_label.configure(text=f"Late steps (last segment): {s['late_steps']:,}")
        else:
            self.position_title.configure(text="Position (microsteps)")
            self.speed_title.configure(text="Planned speed (RPM)")
            self.position.configure(text=f"{s['position']:,}")
            self.turns.configure(text=f"{turns:,.3f} turns{mm}")
            self.speed.configure(text=f"{self.from_pico('speed', s['planned_speed']):,.1f}")
            self.step_rate.configure(text=f"{s['planned_speed']:,.0f} microsteps/s")
            used = s["queued_packets"]
            self.queue_label.configure(text=(
                f"Queue now: {used} of {RING_BATCHES} batches   •   {used * BATCH_BYTES:,} of "
                f"{RING_BATCHES * BATCH_BYTES:,} bytes"))
        driver = "ON" if s["enabled"] else "off (dry run)" if s["dry"] else "off"
        motion = "moving" if s["moving"] else f"idle (last move: {s['result']})"
        certain = "" if s["position_certain"] else "   •   position uncertain"
        self.state.configure(text=f"Driver {driver}   •   {motion}{certain}")

    # ---- connection ----

    def connect(self):
        port = self.fixed_port
        if not port:
            ports = [p.device for p in list_ports.comports() if p.vid == 0x2E8A]
            if len(ports) != 1:
                self.log(f"Found several Picos, choose one with --port: {', '.join(ports)}"
                         if ports else "No Pico found. Plug it in, then click Connect.")
                return
            port = ports[0]
        try:
            self.link = Link(port)
        except (OSError, serial.SerialException) as error:
            self.log(f"Can't open {port}. Close any other program using it, such as "
                     f"miniterm (Ctrl+]), then click Connect. [{error}]")
            return
        self.connection.configure(text=f"Connecting to {port}…")
        self._refresh()

    def toggle_connection(self):
        if self.link:
            self.begin_shutdown(self.drop_link)
        else:
            self.connect()

    def drop_link(self):
        if self.link:
            self.link.close()
        self.link = self.status = self.move_token = None
        if self.gcode_run:
            self.gcode_run = None
            self.gcode_progress.configure(text="Stopped: lost connection to the Pico")
        self.dry_by_us = False
        self.connection.configure(text="Not connected")
        self._refresh()

    def connection_lost(self, reason):
        shutdown, self.shutdown = self.shutdown, None
        self.drop_link()
        warning = ("Lost contact with the Pico. The motor may still be moving and the driver "
                   "may still be on. Switch off motor power if you're unsure.")
        self.log(f"{warning} [{reason}]")
        if shutdown:  # the user was closing: make sure they see this first
            messagebox.showwarning("Stepper dashboard", warning)
            shutdown["then"]()

    def send(self, command, callback=None, quiet=False):
        if not self.link:
            return False
        if not quiet:
            self.log(f"> {command}")
        try:
            self.link.send(command, callback)
        except (OSError, serial.SerialException) as error:
            self.connection_lost(error)
            return False
        return True

    def _tick(self):
        link = self.link
        while link and link is self.link:
            try:
                message = link.incoming.get_nowait()
            except queue.Empty:
                break
            self._handle(message)
        if self.link and self.link.timed_out():
            self.connection_lost("no reply")
        elif (self.link and self.link.synced and not self.shutdown
              and time.monotonic() - self.last_poll >
              (RUN_POLL_MS if self.gcode_run else POLL_MS) / 1000):
            self.last_poll = time.monotonic()
            if not any(command == "status" for command, *_ in self.link.pending):
                self.send("status", quiet=True)
        try:
            self.root.after(30, self._tick)
        except tk.TclError:
            pass  # the window was just closed

    def _handle(self, m):
        kind = m.get("type")
        if kind == "lost":
            self.connection_lost(m["message"])
            return
        if not self.link.synced:
            if kind == "error" and m.get("message") == "line too long":
                self.link.synced = True
                # Stop or Abort may already be waiting, and its reply comes next.
                self.connection.configure(text=f"Connected to {self.link.serial.port}")
                self.log("Connected")
                self.send("params", self._load_settings, quiet=True)
            return
        if kind == "finished":  # sent on its own, not as a reply
            self.status = m
            if m.get("axes") == "xy":
                self.log(f"Moves {m['result']} in {m['elapsed_us'] / 1e6:.3f} s, now at "
                         f"X {m['position']:,} Y {m['position_y']:,}")
            else:
                self.log(f"Move {m['result']}: {m['emitted_steps']:,} of {m['planned_steps']:,} "
                         f"planned steps in {m['elapsed_us'] / 1e6:.3f} s")
            self._gcode_finished(m)
        elif self.link.pending:
            command, callback, _sent = self.link.pending.popleft()
            if kind == "status":
                self.status = m
                self._gcode_room(m)
            elif kind == "error" and not command.startswith("j "):  # _moves_answered logs those
                self.log(f"'{command}' failed: {m['message']}")
            if callback:
                callback(m)
        if self.root_alive():
            self._refresh()

    def root_alive(self):
        try:
            return bool(self.root.winfo_exists())
        except tk.TclError:
            return False

    def _load_settings(self, m):
        if m["type"] == "params":
            if "a2" not in m:
                self.log("This Pico has older firmware without A2, so moves won't start. "
                         "Flash the new firmware.")
                return
            for name, *_ in SETTINGS:
                self.vars[name].set(f"{round(self.from_pico(name, m[name]), 3):.10g}")
            # The Pico starts with the A4988 after a reset, so tell it which driver is wired.
            if "driver" not in m:
                if self.uln:
                    self.log("This Pico's firmware has no ULN2003 support. Flash the new firmware.")
                return
            if "axes" not in m and self.xy:
                self.log("This Pico's firmware has no X/Y mode. Flash the new firmware.")
                return
            now = (f"xy on {m['coils']}" if m.get("axes") == "xy" else
                   f"driver uln2003 {m['coils']}" if m["driver"] == "uln2003" else "driver a4988")
            if self.driver_command() != now:
                if m.get("axes") == "xy":
                    self.send("xy off")
                self.send(self.driver_command())

    # ---- actions ----

    def enable(self):
        if self.status and self.status["dry"]:
            self.send("dry off")
        self.dry_by_us = False
        self.send("enable")

    def read_settings(self, names=None):
        """Return the settings in the Pico's units, or raise ValueError with a message."""
        values = {}
        for name, label, low, high, _step in SETTINGS:
            if names and name not in names:
                continue
            try:
                value = self.to_pico(name, float(self.vars[name].get()))
            except ValueError:
                raise ValueError(f"{label}: enter a number") from None
            if not low <= value <= high:  # also rejects nan
                where = f" at {self._microstep_name()}" if name in RPM_SETTINGS else ""
                raise ValueError(f"{label}: must be between {self.from_pico(name, low):,.10g} "
                                 f"and {self.from_pico(name, high):,.10g}{where}")
            values[name] = value
        return {**values, **FIXED_SETTINGS}

    def read_inputs(self, direction):
        """Return (settings, signed microsteps), or raise ValueError with a message."""
        values = self.read_settings()
        try:
            distance = float(self.distance.get())
            if self.unit.get() == "turns":
                distance *= self.axis_steps_per_turn(self.move_axis.get() if self.xy else "X")
            steps = round(distance)
        except (ValueError, OverflowError):
            raise ValueError("Distance: enter a number") from None
        if not 1 <= steps <= MAX_MOVE:
            raise ValueError("Distance: must be positive, at least 1 microstep and at most "
                             f"{MAX_MOVE:,}. Use the Back button to reverse.")
        return values, direction * steps

    def start_move(self, direction):
        if self.move_token is not None:
            return
        if self.xy:
            self._start_xy_move(direction)
            return
        try:
            values, steps = self.read_inputs(direction)
        except ValueError as error:
            self.log(str(error))
            return
        # Send every setting, and move only once they have all been accepted.
        # Stop, Abort, an error or a disconnect clears the token, cancelling it.
        token = self.move_token = object()
        waiting = set(values)

        def accepted(name, reply):
            if self.move_token is not token:
                return
            if reply["type"] != "params":
                self.move_token = None
                self.log("Move cancelled: a setting was rejected")
                return
            waiting.discard(name)
            if not waiting:
                self.send(f"move {steps}", lambda _reply: self._move_answered(token))

        for name, value in values.items():
            if not self.send(f"set {name} {value:.10g}", lambda r, n=name: accepted(n, r),
                             quiet=True):
                return
        self._refresh()

    def _start_xy_move(self, direction):
        """One axis as a joined move, in that axis's own microsteps (weight 1)."""
        axis = self.move_axis.get()
        per_rpm = self.axis_steps_per_turn(axis) / 60
        try:
            _values, steps = self.read_inputs(direction)
            limit = self.read_settings(("limit_us",))["limit_us"]
            speed = float(self.vars["speed"].get()) * per_rpm
            accel = float(self.vars["accel"].get()) * per_rpm
            if not 1 <= speed <= 150000 or not 1 <= accel <= 2000000:
                raise ValueError(f"{axis}: speed must be 1-150,000 microsteps/s and acceleration "
                                 "1-2,000,000 microsteps/s²")
            if abs(steps) > 8_000_000:
                raise ValueError("Distance: at most 8,000,000 microsteps in X/Y mode")
        except ValueError as error:
            self.log(str(error))
            return
        move = f"{steps} 0" if axis == "X" else f"0 {steps}"
        token = self.move_token = object()
        commands = [(f"set limit_us {limit:.10g}", "params"), (f"set queue_us {FIXED_SETTINGS['queue_us']}", "params"),
                    (f"join begin {accel:.10g} 1", "joined"), (f"j {move} {speed:.10g}", "joined"),
                    ("join end", "joined")]

        def next_command(reply=None, at=0):
            if self.move_token is not token:
                return
            if reply is not None and reply["type"] != commands[at - 1][1]:
                self.move_token = None
                self.log("Move cancelled: the Pico refused it")
                if at > 3:  # moves were started
                    self.send("stop")
                return
            if at == len(commands):
                self._move_answered(token)
                return
            self.send(commands[at][0], lambda r: next_command(r, at + 1), quiet=True)

        next_command()
        self._refresh()

    def _move_answered(self, token):
        if self.move_token is token:
            self.move_token = None
            self.send("status", quiet=True)

    def stop(self):
        self.move_token = None
        self.send("stop")
        self._cancel_gcode()

    def abort(self):
        self.move_token = None
        self.send("abort")
        self._cancel_gcode()

    # ---- G-code ----

    def read_limits(self):
        """Return the G-code limits, or raise ValueError with a message. The boxes are in RPM
        and RPM/s, and max_speed (mm/s) and max_accel (mm/s²) are worked out from them."""
        values = {}
        for name, label, _default in GCODE_SETTINGS:
            try:
                values[name] = float(self.gcode_vars[name].get())
            except ValueError:
                raise ValueError(f"{label}: enter a number") from None
            if not (values[name] > 0 and math.isfinite(values[name])):
                raise ValueError(f"{label}: must be more than 0")
        if not 0.01 <= values["mm_per_turn"] <= 10000:
            raise ValueError("mm per turn: must be between 0.01 and 10,000")
        values["max_speed"] = values["max_rpm"] * values["mm_per_turn"] / 60
        values["max_accel"] = values["max_rpm_s"] * values["mm_per_turn"] / 60
        per_rpm = self.steps_per_turn / 60  # microsteps/s at 1 RPM
        for name, label, most in (("max_rpm", "Max speed", gcode.PICO_MAX_SPEED),
                                  ("max_rpm_s", "Max acceleration", gcode.PICO_MAX_ACCEL)):
            if not 1 <= values[name] * per_rpm <= most:
                raise ValueError(f"{label}: must be between {1 / per_rpm:,.4g} and "
                                 f"{most / per_rpm:,.6g} at {self._microstep_name()}")
        if self.xy:
            if not 0.01 <= values["y_mm_per_turn"] <= 10000:
                raise ValueError("Y mm per turn: must be between 0.01 and 10,000")
            values["y_max_speed"] = values["y_max_rpm"] * values["y_mm_per_turn"] / 60
            # One acceleration along the path, so neither axis goes over its own.
            values["max_accel"] = min(values["max_accel"],
                                      values["max_rpm_s"] * values["y_mm_per_turn"] / 60)
            per_rpm = self.y_steps_per_turn / 60
            for name, label, most in (("y_max_rpm", "Y max speed", gcode.PICO_MAX_SPEED),
                                      ("max_rpm_s", "Max acceleration (Y)", gcode.PICO_MAX_ACCEL)):
                if not 1 <= values[name] * per_rpm <= most:
                    raise ValueError(f"{label}: must be between {1 / per_rpm:,.4g} and "
                                     f"{most / per_rpm:,.6g} at {self.y_microstep_choice.get()}")
        return values

    def _show_gcode_limits(self):
        try:
            limits = self.read_limits()
        except ValueError:
            for label in self.gcode_rates.values():
                label.configure(text="")
            return
        per_turn = limits["mm_per_turn"]
        per_rpm = self.steps_per_turn / 60
        self.gcode_rates["max_rpm"].configure(
            text=f"{limits['max_rpm'] * per_rpm:,.0f} µsteps/s  (F{limits['max_speed'] * 60:,.0f})")
        self.gcode_rates["max_rpm_s"].configure(
            text=f"{limits['max_rpm_s'] * per_rpm:,.0f} µsteps/s²")
        self.gcode_rates["mm_per_turn"].configure(
            text=f"{self.steps_per_turn / per_turn:,.2f} microsteps/mm")
        if self.xy:
            per_rpm = self.y_steps_per_turn / 60
            self.gcode_rates["y_max_rpm"].configure(
                text=f"{limits['y_max_rpm'] * per_rpm:,.0f} µsteps/s  (F{limits['y_max_speed'] * 60:,.0f})")
            self.gcode_rates["y_mm_per_turn"].configure(
                text=f"{self.y_steps_per_turn / limits['y_mm_per_turn']:,.2f} microsteps/mm")

    def open_gcode(self):
        path = filedialog.askopenfilename(
            parent=self.root, title="Open G-code",
            filetypes=[("G-code", "*.gcode *.nc *.ngc *.g *.txt"), ("All files", "*")])
        if path:
            self.load_gcode(path)

    def load_gcode(self, path):
        try:
            text = Path(path).read_text(errors="replace")
        except OSError as error:
            self.log(f"Can't open {path}: {error}")
            return
        self.gcode_text.delete("1.0", "end")
        self.gcode_text.insert("1.0", text)
        self.gcode_text.edit_reset()  # so Undo can't bring back the old text
        self.log(f"Opened {Path(path).name} ({len(text.splitlines()):,} lines)")
        self.check_gcode()

    def check_gcode(self, position=None, position_y=None):
        """Show what the program would do. Returns (program, limits), or None if it can't run."""
        if position is None:
            position = self.status["position"] if self.status else 0
        if position_y is None:
            position_y = self.status.get("position_y", 0) if self.status else 0
        try:
            limits = self.read_limits()
        except ValueError as error:
            self.gcode_result.configure(text=str(error))
            return None
        self._save_config()
        per_mm = self.steps_per_turn / limits["mm_per_turn"]
        y_per_mm = self.y_steps_per_turn / limits["y_mm_per_turn"]
        y = (y_per_mm, limits["y_max_speed"], position_y) if self.xy else None
        program = gcode.parse(self.gcode_text.get("1.0", "end-1c"), per_mm, limits["max_speed"],
                              position, self.x_only.get(), y)
        if program.errors:
            shown = [f"Line {number}: {message}" for number, message in program.errors[:5]]
            if len(program.errors) > 5:
                shown.append("…and more")
            self.gcode_result.configure(text="Can't run this:\n" + "\n".join(shown))
            return None
        start = f"X{position / per_mm:,.3f}" + (f" Y{position_y / y_per_mm:,.3f}" if y else "")
        if not program.jobs:
            self.gcode_result.configure(text="There's nothing to run. Every move may already "
                                             f"be at {start}.")
            return None
        weight = gcode.weight(per_mm, y_per_mm)
        seconds, top = gcode.estimate(program, limits["max_accel"] * per_mm, weight,
                                      CORNER_MM_S * per_mm)
        moves = program.moves
        if y:
            distance = sum(math.hypot(m[0] / per_mm, m[1] / y_per_mm) for m in moves)
            lines = [f"{len(moves):,} moves, {distance:,.1f} mm, from {start} to "
                     f"X{program.end:,.3f} Y{program.end_y:,.3f}",
                     f"About {seconds:,.1f} s, up to {top / per_mm:,.1f} mm/s along the path"]
        else:
            distance = sum(abs(steps) for steps, _speed in moves) / per_mm
            lines = [f"{len(moves):,} moves, {distance:,.1f} mm, from {start} to "
                     f"X{program.end:,.3f}",
                     f"About {seconds:,.1f} s, up to {top / per_mm:,.1f} mm/s "
                     f"({top * 60 / self.steps_per_turn:,.0f} RPM)"]
        if program.slowed:
            some = ", ".join(str(n) for n in program.slowed[:8])
            more = "…" if len(program.slowed) > 8 else ""
            lines.append(f"{len(program.slowed):,} moves slowed to the max speed (lines {some}{more})")
        if program.skipped:
            lines.append(f"{'X/Y' if y else 'X'} only: skipped parts of {program.skipped:,} lines")
        if program.too_short:
            lines.append(f"{program.too_short:,} moves are under a microstep, so they're "
                         "added to the next one")
        self.gcode_result.configure(text="\n".join(lines))
        return program, limits

    def run_gcode(self):
        if not self.run_button.instate(["!disabled"]) or self.gcode_run:
            return
        # The position shown may be old, e.g. just after Zero position, so ask for it.
        run = self.gcode_run = GcodeRun(None, None, self.test_run.get(), self.xy)
        if self.send("status", lambda m: self._prepare_gcode(run, m), quiet=True):
            self._refresh()

    def _prepare_gcode(self, run, m):
        if self.gcode_run is not run:
            return
        checked = self.check_gcode(m["position"], m.get("position_y", 0)) if not m["moving"] else None
        if not checked:
            self._end_gcode(run, "Not started" + (": the motor is moving" if m["moving"] else ""))
            return
        if not run.test and not m["position_certain"]:
            self.log("The position is uncertain, so X0 may not be where you expect. "
                     "Stop and click Zero position if that matters.")
        program, limits = checked
        run.program = program
        per_mm = self.steps_per_turn / limits["mm_per_turn"]
        run.accel = limits["max_accel"] * per_mm
        run.weight = gcode.weight(per_mm, self.y_steps_per_turn / limits["y_mm_per_turn"])
        try:
            settings = self.read_settings(("limit_us",))
        except ValueError as error:
            self._end_gcode(run, f"Not started: {error}")
            return
        commands = [f"set {name} {value:.10g}" for name, value in settings.items()]
        commands.append(f"set cores {self.cores.get()}")
        if run.xy:
            commands.append(f"set corner {CORNER_MM_S * per_mm:.10g}")
        if run.test:
            commands.insert(0, "dry on")
            self.dry_by_us = True
        waiting = [len(commands)]

        def accepted(reply):
            if self.gcode_run is not run:
                return
            if reply["type"] == "error":
                self._end_gcode(run, "Not started: the Pico refused a setting")
                return
            waiting[0] -= 1
            if not waiting[0]:
                self._start_job(run)

        for command in commands:
            if not self.send(command, accepted, quiet=True):
                return

    def _start_job(self, run):
        if self.gcode_run is not run:
            return
        run.timer = None
        if run.job >= len(run.program.jobs):
            self._end_gcode(run, "Finished" + (" the test run" if run.test else ""))
            return
        run.sent = run.free = run.unanswered = 0
        run.ended = False
        if not run.program.jobs[run.job].moves:  # only a pause
            self._pause_gcode(run)
            return
        run.state = "moving"
        weight = f" {run.weight:.10g}" if run.xy else ""
        self.send(f"join begin {run.accel:.10g}{weight}", lambda m: self._job_started(run, m))

    def _job_started(self, run, m):
        if self.gcode_run is not run:
            return
        if m["type"] != "joined":
            self._end_gcode(run, f"Stopped: {m.get('message')}")
            return
        run.free = m["free_moves"]
        self._send_moves(run)

    def _send_moves(self, run):
        if self.gcode_run is not run or run.stopping or run.state != "moving" or run.ended:
            return
        while True:
            more = run.next_line()
            if not more:
                break
            line, count = more
            if not self.send(line, lambda m, n=count: self._moves_answered(run, n, m), quiet=True):
                return
        if run.sent == len(run.program.jobs[run.job].moves):
            run.ended = True
            self.send("join end", lambda m: self._job_ended(run, m), quiet=True)
        self._show_progress(run)

    def _moves_answered(self, run, count, m):
        if self.gcode_run is not run:
            return
        run.unanswered -= count
        if m["type"] == "joined":
            run.free = m["free_moves"]
            self._send_moves(run)
        elif not run.stopping:
            self._fail_gcode(run, m)

    def _job_ended(self, run, m):
        if self.gcode_run is run and m["type"] != "joined" and not run.stopping:
            self._fail_gcode(run, m)

    def _fail_gcode(self, run, m):
        run.stopping = True
        self.log(f"The Pico refused some G-code moves: {m.get('message')}. Stopping.")
        self.send("stop")

    def _gcode_room(self, m):
        run = self.gcode_run
        if run and run.state == "moving" and m.get("joined") and not run.ended:
            run.free = m["free_moves"]
            self._send_moves(run)

    def _gcode_finished(self, m):
        run = self.gcode_run
        if not run or run.state != "moving":
            return
        if m["result"] != "complete" or run.stopping or not run.ended:
            reason = {"stopped": "Stopped", "complete": "Stopped", "aborted": "Aborted",
                      "host_timeout": "Stopped: the dashboard was too slow to reply"}.get(
                          m["result"], f"Stopped: {m['result']}")
            self._end_gcode(run, reason)
            return
        self._pause_gcode(run)

    def _pause_gcode(self, run):
        seconds = run.program.jobs[run.job].pause
        run.state = "pausing"
        run.job += 1
        self.gcode_progress.configure(text=f"Pausing for {seconds:g} s" if seconds else "")
        run.timer = self.root.after(round(seconds * 1000), lambda: self._start_job(run))

    def _cancel_gcode(self):
        run = self.gcode_run
        if not run:
            return
        run.stopping = True  # if it's moving, it ends when the Pico says it has stopped
        if run.state != "moving":
            self._end_gcode(run, "Stopped")

    def _end_gcode(self, run, text):
        if self.gcode_run is not run:
            return
        self.gcode_run = None
        if run.timer:
            self.root.after_cancel(run.timer)
        self.log(f"G-code: {text}")
        self.gcode_progress.configure(text=text)
        if self.dry_by_us:
            self.dry_by_us = False
            self.send("dry off", quiet=True)
        self.send("status", quiet=True)
        self._refresh()

    def _show_progress(self, run):
        jobs = run.program.jobs
        which = f"Part {run.job + 1} of {len(jobs)}: " if len(jobs) > 1 else ""
        self.gcode_progress.configure(text=f"{which}sent {run.sent:,} of "
                                           f"{len(jobs[run.job].moves):,} moves")

    # ---- leaving: stop, wait, disable, then close ----

    def begin_shutdown(self, then):
        if self.shutdown:
            self.shutdown["then"] = then  # e.g. window closed while disconnecting
            return
        if not self.link:
            then()
            return
        self.shutdown = {"then": then, "started": time.monotonic(), "aborted": False}
        self.move_token = None
        self.gcode_run = None
        self._save_config()
        self.connection.configure(text="Stopping the motor and turning the driver off…")
        if self.send("stop") and self.send("status", self._shutdown_status, quiet=True):
            self._refresh()

    def _shutdown_status(self, m):
        state = self.shutdown
        if not state:
            return
        if not m.get("moving", True):
            if self.dry_by_us:
                self.dry_by_us = False
                self.send("dry off")
            self.send("disable", self._shutdown_done)
            return
        if not state["aborted"] and time.monotonic() - state["started"] > BRAKE_TIMEOUT:
            state["aborted"] = True
            self.send("abort")
        self.root.after(50, self._shutdown_poll)

    def _shutdown_poll(self):
        if self.shutdown:
            self.send("status", self._shutdown_status, quiet=True)

    def _shutdown_done(self, m):
        if not self.shutdown:
            return
        if m["type"] != "ok":
            self.connection_lost(f"disable failed: {m.get('message')}")
            return
        then = self.shutdown["then"]
        self.shutdown = None
        self.log("Motor stopped, driver off")
        self.drop_link()
        then()


def main():
    parser = argparse.ArgumentParser(description="Stepper dashboard")
    parser.add_argument("--port", help="serial port (default: find the Pico)")
    parser.add_argument("--scale", type=float, help="make the window bigger, e.g. 1.5")
    args = parser.parse_args()
    root = tk.Tk()
    if args.scale:
        root.tk.call("tk", "scaling", float(root.tk.call("tk", "scaling")) * args.scale)
    App(root, args.port)
    root.mainloop()


if __name__ == "__main__":
    main()
