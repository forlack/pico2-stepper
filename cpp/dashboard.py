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
from tkinter import messagebox, ttk

import serial
from serial.tools import list_ports

FULL_STEPS_PER_TURN = 200
MICROSTEPS = {"Full step": 1, "1/2": 2, "1/4": 4, "1/8": 8, "1/16": 16, "1/32": 32}
CONFIG = Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config") / "stepper-dashboard.json"
MAX_MOVE = 1_000_000_000
POLL_MS = 150
REPLY_TIMEOUT = 2.0
BRAKE_TIMEOUT = 5.0  # on exit: abort if a normal stop takes longer than this

# name, label, min, max, spinbox increment. The limits are the firmware's, so for
# RPM_SETTINGS they are in microsteps/s. The boxes and increments use RPM and RPM/s.
SETTINGS = [
    ("speed", "Speed (RPM)", 1, 150000, 50),
    ("accel", "Acceleration (RPM/s)", 1, 2000000, 100),
    ("start", "Start/end speed (RPM)", 1, 5000, 1),
    ("batch_us", "Batch length (µs)", 500, 100000, 500),
    ("queue_us", "Queue length (µs)", 5000, 100000, 5000),
    ("limit_us", "A2 timing limit (µs)", 1, 25, 1),
]
PACKING = {"Normal (fixed batch length)": 0, "A2 (timing limit)": 1}  # the Pico's "a2" setting
RPM_SETTINGS = {"speed": "µsteps/s", "accel": "µsteps/s²", "start": "µsteps/s"}

# These match the firmware (pio_batch_stepper.hpp).
BATCH_BYTES = 8     # two 32-bit words
RING_BATCHES = 128  # this memory is always reserved, whatever the move
MIN_QUEUED = 4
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
        # limit (or half a step gap). This comes out up to about 10% high.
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
        self.serial.write(b"#" * 120 + b"\n")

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


class App:
    def __init__(self, root, port=None):
        self.root = root
        self.fixed_port = port
        self.link = None
        self.status = None
        self.move_token = None   # identifies the move waiting for its settings
        self.shutdown = None     # {"then": function, "started": time} while closing
        self.last_poll = 0.0
        self.vars = {name: tk.StringVar() for name, *_ in SETTINGS}
        self.packing = tk.StringVar(value=next(iter(PACKING)))
        self.microsteps = self._load_microsteps()
        self.microstep_choice = tk.StringVar(value=self._microstep_name())
        self._build()
        root.protocol("WM_DELETE_WINDOW", lambda: self.begin_shutdown(root.destroy))
        root.bind("<Escape>", lambda _event: self.abort())
        self._refresh()
        self._tick()
        self.connect()

    # ---- microstepping: must match the driver's switches, which software can't set ----

    @property
    def steps_per_turn(self):
        return FULL_STEPS_PER_TURN * self.microsteps

    def to_pico(self, name, value):
        return value * self.steps_per_turn / 60 if name in RPM_SETTINGS else value

    def from_pico(self, name, value):
        return value * 60 / self.steps_per_turn if name in RPM_SETTINGS else value

    def _microstep_name(self):
        return next(name for name, value in MICROSTEPS.items() if value == self.microsteps)

    def _load_microsteps(self):
        try:
            value = json.loads(CONFIG.read_text())["microsteps"]
        except (OSError, ValueError, KeyError, TypeError):
            return 4
        return value if value in MICROSTEPS.values() else 4

    def change_microsteps(self):
        new = MICROSTEPS[self.microstep_choice.get()]
        if new == self.microsteps:
            return
        if not self.microstep_box.instate(["!disabled"]):
            self.microstep_choice.set(self._microstep_name())
            return
        # RPM and turns stay as they are. Only a distance in microsteps must change.
        ratio = new / self.microsteps
        self.microsteps = new
        if self.unit.get() == "microsteps":
            try:
                self.distance.set(f"{float(self.distance.get()) * ratio:.10g}")
            except ValueError:
                pass  # blank or invalid: checked when a move starts
        try:
            CONFIG.parent.mkdir(parents=True, exist_ok=True)
            CONFIG.write_text(json.dumps({"microsteps": new}) + "\n")
        except OSError as error:
            self.log(f"Could not save the microstep setting: {error}")
        self.log(f"Microstepping is now {self._microstep_name()} ({self.steps_per_turn:,} per "
                 "turn). RPM and RPM/s are unchanged. The switches must match. "
                 "Click Zero position, because the old count used the old setting.")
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

        main = ttk.Frame(self.root, padding=14)
        main.grid(sticky="nsew")
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(0, weight=1)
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
        ttk.Label(live, text="Position (microsteps)").grid(row=0, column=0, sticky="w")
        ttk.Label(live, text="Planned speed (RPM)").grid(row=0, column=1, sticky="w")
        self.position = ttk.Label(live, style="Big.TLabel")
        self.position.grid(row=1, column=0, sticky="w")
        self.speed = ttk.Label(live, style="Big.TLabel")
        self.speed.grid(row=1, column=1, sticky="w")
        self.turns = ttk.Label(live)
        self.turns.grid(row=2, column=0, sticky="w")
        self.step_rate = ttk.Label(live)
        self.step_rate.grid(row=2, column=1, sticky="w")
        self.state = ttk.Label(live)
        self.state.grid(row=3, column=0, columnspan=2, sticky="w", pady=(8, 0))
        self.queue_label = ttk.Label(live)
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
        ttk.Label(settings, text="Packing").grid(row=row, column=0, sticky="w", pady=2)
        ttk.Combobox(settings, textvariable=self.packing, values=list(PACKING), state="readonly",
                     width=26).grid(row=row, column=1, columnspan=2, padx=8, sticky="w")
        self.packing.trace_add("write", lambda *_: self._show_packing())
        self._show_packing()
        row += 1
        ttk.Label(settings, text="Microstepping (must match the switches)").grid(
            row=row, column=0, sticky="w", pady=2)
        self.microstep_box = ttk.Combobox(settings, textvariable=self.microstep_choice,
                                          values=list(MICROSTEPS), state="readonly", width=10)
        self.microstep_box.grid(row=row, column=1, padx=8)
        self.microstep_box.bind("<<ComboboxSelected>>", lambda _event: self.change_microsteps())
        self.turn_label = ttk.Label(settings)
        self.turn_label.grid(row=row, column=2, sticky="w")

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
        self.estimate = ttk.Label(distance, justify="left")
        distance.columnconfigure(3, weight=1)  # takes the extra width
        self.estimate.grid(row=1, column=0, columnspan=4, sticky="w", pady=(8, 0))
        for var in (*self.vars.values(), self.packing, self.distance, self.unit):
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
        ttk.Label(main, text="Abort is not a safety stop: keep the motor power switch in reach. "
                             "Closing this window stops the motor and turns the driver off.",
                  wraplength=480).grid(sticky="w", pady=(8, 0))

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

    def _show_packing(self):
        # Only one of these is used, depending on the packing.
        a2 = PACKING[self.packing.get()] == 1
        self.spinboxes["batch_us"].state(["disabled" if a2 else "!disabled"])
        self.spinboxes["limit_us"].state(["!disabled" if a2 else "disabled"])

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
            self.estimate.configure(text="Estimate: check the settings and distance\n\n")
            return
        batches, seconds, queued = estimate_move(steps, values)
        self.estimate.configure(text=(
            f"Estimate: about {batches:,} batches, {seconds:,.2f} s\n"
            f"Queue memory at full speed: about {format_bytes(queued * BATCH_BYTES)} ({queued} batches)\n"
            f"Total sent through the queue: about {format_bytes(batches * BATCH_BYTES)}"))

    def _refresh(self):
        s = self.status
        ready = bool(self.link and self.link.synced and s and not self.shutdown)
        idle = ready and not s["moving"] and self.move_token is None

        def allow(widget, allowed):
            widget.state(["!disabled" if allowed else "disabled"])

        allow(self.connect_button, not self.shutdown)
        self.connect_button.configure(text="Disconnect" if self.link else "Connect")
        allow(self.enable_button, idle and not s["enabled"])
        allow(self.disable_button, idle and s["enabled"])
        allow(self.zero_button, idle)
        # Switches should only be changed with the driver off.
        allow(self.microstep_box, idle and not s["enabled"])
        self.turn_label.configure(text=f"{self.steps_per_turn:,}/turn")
        allow(self.back, idle and s["enabled"])
        allow(self.forward, idle and s["enabled"])
        # Stop and Abort stay usable whenever there is a connection.
        allow(self.stop_button, bool(self.link))
        allow(self.abort_button, bool(self.link))

        if not s:
            for label in (self.position, self.speed):
                label.configure(text="–")
            for label in (self.turns, self.step_rate, self.state, self.queue_label):
                label.configure(text="")
            return
        self.position.configure(text=f"{s['position']:,}")
        self.turns.configure(text=f"{s['position'] / self.steps_per_turn:,.3f} turns")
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
              and time.monotonic() - self.last_poll > POLL_MS / 1000):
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
            self.log(f"Move {m['result']}: {m['emitted_steps']:,} of {m['planned_steps']:,} "
                     f"planned steps in {m['elapsed_us'] / 1e6:.3f} s")
        elif self.link.pending:
            command, callback, _sent = self.link.pending.popleft()
            if kind == "status":
                self.status = m
            elif kind == "error":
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
            self.packing.set(next(name for name, value in PACKING.items() if value == m["a2"]))
            for name, *_ in SETTINGS:
                self.vars[name].set(f"{round(self.from_pico(name, m[name]), 3):.10g}")

    # ---- actions ----

    def enable(self):
        if self.status and self.status["dry"]:
            self.send("dry off")
        self.send("enable")

    def read_settings(self):
        """Return the settings in the Pico's units, or raise ValueError with a message."""
        values = {}
        for name, label, low, high, _step in SETTINGS:
            try:
                value = self.to_pico(name, float(self.vars[name].get()))
            except ValueError:
                raise ValueError(f"{label}: enter a number") from None
            if not low <= value <= high:  # also rejects nan
                where = f" at {self._microstep_name()}" if name in RPM_SETTINGS else ""
                raise ValueError(f"{label}: must be between {self.from_pico(name, low):,.10g} "
                                 f"and {self.from_pico(name, high):,.10g}{where}")
            values[name] = value
        values["a2"] = PACKING[self.packing.get()]
        return values

    def read_inputs(self, direction):
        """Return (settings, signed microsteps), or raise ValueError with a message."""
        values = self.read_settings()
        try:
            distance = float(self.distance.get())
            if self.unit.get() == "turns":
                distance *= self.steps_per_turn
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

    def _move_answered(self, token):
        if self.move_token is token:
            self.move_token = None
            self.send("status", quiet=True)

    def stop(self):
        self.move_token = None
        self.send("stop")

    def abort(self):
        self.move_token = None
        self.send("abort")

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
        self.connection.configure(text="Stopping the motor and turning the driver off…")
        if self.send("stop") and self.send("status", self._shutdown_status, quiet=True):
            self._refresh()

    def _shutdown_status(self, m):
        state = self.shutdown
        if not state:
            return
        if not m.get("moving", True):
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
