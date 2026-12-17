#!/usr/bin/env python3
"""Stepper dashboard.  Usage: python3 dashboard.py [--port /dev/ttyACM0] [--config FILE] [--scale 1.5]"""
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
import machine
import motion_link as ml

# Drivers, pins and microstepping come from a machine config (machine.py, config/). The
# Pico keeps one in flash (`cfg`): the dashboard reads it on connect, and its editor saves it.
# Settings saved before config files: which example matches them.
OLD_DRIVERS = {"a4988": "a4988.cfg", "uln2003": "byj-uln2003.cfg",
               "byj_a4988": "byj-bipolar-a4988.cfg"}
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
# G-code limits come from the machine config ([printer] and each stepper, in mm as in
# Klipper). The panel shows them: name, label, and whether it's a Y row.
GCODE_LIMITS = [
    ("max_velocity", "Max speed", False),
    ("max_accel", "Max acceleration (path)", False),
    ("rotation_distance", "mm per turn", False),
    ("y_max_velocity", "Y max speed", True),
    ("y_rotation_distance", "Y mm per turn", True),
]
X_LABELS = {"max_velocity": "X max speed", "rotation_distance": "X mm per turn"}
MAX_LINE = 90      # older firmware's limit for a command is just over this
# USB vendor IDs: the Raspberry Pi Pico, then the USB-serial chips of ESP32 dev boards
# (Silicon Labs CP210x, WCH CH340, FTDI) and Espressif's own USB.
PICO_USB_ID = 0x2E8A
BOARD_USB_IDS = {PICO_USB_ID, 0x10C4, 0x1A86, 0x0403, 0x303A}
# G-code run by the board (firmware that reports its board): `g LINE` commands.
BOARD_LINE = 253      # a command can be 255 characters
BOARD_LINE_ROOM = 128  # the board takes a line only with this many moves free (gcode_runner.hpp)
BOARD_IN_FLIGHT = 16  # lines sent before their replies come
BOARD_MAX_SEGMENTS = 126  # pieces a wall plotter's line is cut into at most (gcode_runner.hpp)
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


# The Pico keeps the config's text: one `cfg + LINE` command per line (firmware saved_config.hpp).
PICO_CONFIG_LINE = 240
PICO_CONFIG_TEXT = 3800


def config_lines(text):
    """The lines to send to the Pico, or a ConfigError if it can't keep them."""
    lines = [line.rstrip("\r") for line in text.rstrip("\r\n").split("\n")] if text.strip() else []
    for number, line in enumerate(lines, 1):
        if len(line.encode()) > PICO_CONFIG_LINE:
            raise machine.ConfigError(f"Line {number} is too long for the Pico: keep lines to "
                                      f"{PICO_CONFIG_LINE} characters.")
    size = sum(len(line.encode()) + 1 for line in lines)
    if size > PICO_CONFIG_TEXT:
        raise machine.ConfigError(f"The config is {size:,} bytes, but the Pico keeps up to "
                                  f"{PICO_CONFIG_TEXT:,}. Shorten the comments.")
    return lines


class Link:
    """Serial or WebSocket (ws://...) connection. A thread reads JSON lines; everything else is UI-thread only."""

    def __init__(self, port, pico=True):
        self.ws = port.startswith("ws://")
        if self.ws:
            self.ch = ml.WebSocketChannel(port)
            self.serial = type("_WsPort", (), {"port": port})()
        else:
            # exclusive: refuse to share the port with another program. The Pico only talks
            # once DTR is on. On an ESP32 dev board DTR and RTS drive reset and boot mode, so
            # they stay off, or opening the port could reset it.
            self.ch = None
            self.serial = serial.Serial(None, 115200, timeout=0.1, write_timeout=1, exclusive=True)
            self.serial.port = port
            if not pico:
                self.serial.dtr = self.serial.rts = False
            self.serial.open()
        self.incoming = queue.Queue()
        self.pending = deque()  # (command, callback, time sent), in reply order
        self.synced = False
        self.opened = time.monotonic()
        self.closing = False
        threading.Thread(target=self._read, daemon=True).start()
        # Another program may have left a half-typed command on the Pico, and a
        # plain newline would run it. An over-long line is always rejected, and
        # its error reply marks where our own replies begin.
        self.resynced = False
        self._write_raw(b"#" * 300 + b"\n")  # the firmware takes up to 255

    def _write_raw(self, data):
        if self.ws:
            self.ch.write(data)
        else:
            self.serial.write(data)

    def send_binary(self, data):
        if self.ws:
            self.ch.write_binary(data)
        else:
            self.serial.write(data)

    def resync(self):
        """Once, if no reply came: a board that was starting up may have missed it."""
        if not self.synced and not self.resynced and time.monotonic() - self.opened > 1.0:
            self.resynced = True
            self._write_raw(b"#" * 300 + b"\n")

    def _read(self):
        buffer = b""
        try:
            while not self.closing:
                chunk = self.ch.read() if self.ws else self.serial.read(self.serial.in_waiting or 1)
                if not chunk:
                    continue
                buffer += chunk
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
        self._write_raw((command + "\n").encode())
        self.pending.append((command, callback, time.monotonic()))

    def timed_out(self):
        since = self.pending[0][2] if self.pending else None if self.synced else self.opened
        limit = REPLY_TIMEOUT if self.synced else REPLY_TIMEOUT + 1.0  # see resync()
        return since is not None and time.monotonic() - since > limit

    def close(self):
        self.closing = True
        try:
            if self.ws:
                self.ch.close()
            else:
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
        # Run by the board: lines go to it, and it parses them (or C1 binary batches on ESP32).
        self.board = False
        self.c1 = False
        self.batches, self.c1_total_ops, self.c1_acked_ops = [], 0, 0
        self.in_flight = {}
        self.lines, self.next, self.outstanding, self.room = [], 0, 0, 0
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


class ConfigEditor:
    """A window to edit the machine config, check it and save it on the board."""

    def __init__(self, app):
        self.app = app
        self.saving = False
        window = self.window = tk.Toplevel(app.root)
        window.title("Machine config")
        window.protocol("WM_DELETE_WINDOW", self.close)
        window.columnconfigure(0, weight=1)
        window.rowconfigure(0, weight=1)
        frame = ttk.Frame(window, padding=10)
        frame.grid(sticky="nsew")
        frame.columnconfigure(0, weight=1)
        frame.rowconfigure(1, weight=1)

        top = ttk.Frame(frame)
        top.grid(row=0, column=0, columnspan=2, sticky="ew", pady=(0, 8))
        top.columnconfigure(4, weight=1)
        ttk.Label(top, text="Start from").grid(row=0, column=0)
        self.example = tk.StringVar()
        examples = ttk.Combobox(top, textvariable=self.example, state="readonly", width=22,
                                values=[p.name for p in machine.examples()])
        examples.grid(row=0, column=1, padx=8)
        examples.bind("<<ComboboxSelected>>",
                      lambda _event: self.load_file(machine.CONFIG_DIR / self.example.get()))
        ttk.Button(top, text="Open file…", command=self.open_file).grid(row=0, column=2)
        ttk.Button(top, text="Save as file…", command=self.save_file).grid(row=0, column=3, padx=8)

        self.text = tk.Text(frame, width=78, height=22, undo=True, wrap="none", font="TkFixedFont")
        self.text.grid(row=1, column=0, sticky="nsew")
        scroll = ttk.Scrollbar(frame, command=self.text.yview)
        scroll.grid(row=1, column=1, sticky="ns")
        self.text.configure(yscrollcommand=scroll.set)
        self.result = ttk.Label(frame, wraplength=600, justify="left")
        self.result.grid(row=2, column=0, columnspan=2, sticky="w", pady=(8, 0))
        self.hint = ttk.Label(frame, wraplength=600, justify="left", foreground="#555555")
        self.hint.grid(row=3, column=0, columnspan=2, sticky="w")

        buttons = ttk.Frame(frame)
        buttons.grid(row=4, column=0, columnspan=2, sticky="ew", pady=(8, 0))
        self.check_button = ttk.Button(buttons, text="Check", command=self.check)
        self.save_button = ttk.Button(buttons, text="Save to board", command=self.save)
        self.try_button = ttk.Button(buttons, text="Use without saving", command=self.use)
        self.revert_button = ttk.Button(buttons, text="Revert", command=self.revert)
        self.close_button = ttk.Button(buttons, text="Close", command=self.close)
        for column, widget in enumerate((self.check_button, self.save_button, self.try_button,
                                         self.revert_button)):
            widget.grid(row=0, column=column, padx=(0, 6))
        buttons.columnconfigure(4, weight=1)
        self.close_button.grid(row=0, column=5)
        self.set_text(app.machine_text)
        self.refresh()

    def get_text(self):
        return self.text.get("1.0", "end-1c")

    def set_text(self, text):
        self.text.delete("1.0", "end")  # Ctrl+Z brings back what was there
        self.text.insert("1.0", text)
        self.text.edit_separator()
        self.result.configure(text="")

    def load_file(self, path):
        try:
            self.set_text(Path(path).read_text())
        except OSError as error:
            self.result.configure(text=f"Can't open {path}: {error.strerror or error}")

    def open_file(self):
        path = filedialog.askopenfilename(parent=self.window, initialdir=machine.CONFIG_DIR,
                                          filetypes=[("Config files", "*.cfg"), ("All files", "*")])
        if path:
            self.load_file(path)

    def save_file(self):
        path = filedialog.asksaveasfilename(parent=self.window, defaultextension=".cfg",
                                            filetypes=[("Config files", "*.cfg")])
        if path:
            try:
                Path(path).write_text(self.get_text())
            except OSError as error:
                self.result.configure(text=f"Can't save {path}: {error.strerror or error}")

    def check(self):
        """The machine, or None after showing what's wrong."""
        text = self.get_text()
        try:
            config_lines(text)
            new = machine.parse(text, "config", self.app.board)
        except machine.ConfigError as error:
            self.result.configure(text=str(error), foreground="#b3261e")
            return None
        axes = f"X: {new.x.describe()}." + (f"\nY: {new.y.describe()}." if new.y else "")
        self.result.configure(text=f"OK. {axes}", foreground="")
        return new

    def save(self):
        if self.check() and self.app.save_to_pico(self.get_text(), self._saved):
            self.saving = True
            self.result.configure(text="Saving…", foreground="")
            self.refresh()

    def _saved(self, reply):
        self.saving = False
        if reply.get("type") == "params":
            self.result.configure(text="Saved on the board, and in use.", foreground="")
        else:
            self.result.configure(text=f"Not saved: {reply.get('message')}", foreground="#b3261e")
        self.refresh()

    def use(self):
        if self.check() and self.app.try_config(self.get_text()):
            self.result.configure(text="In use, but not saved: a reset goes back to the board's "
                                       "saved config.", foreground="")

    def revert(self):
        """Back to the board's saved config, or to the one in use if there isn't one."""
        saved = self.app.pico_config
        self.set_text(saved if saved else self.app.machine_text)

    def refresh(self):
        app = self.app
        ready = app.can_change_machine() and not self.saving
        self.save_button.state(["!disabled" if ready and app.pico_config is not False else "disabled"])
        self.try_button.state(["!disabled" if ready else "disabled"])
        if not app.link or not app.status:
            hint = "Not connected: you can edit and check, then save once connected."
        elif app.pico_config is False:
            hint = "This firmware can't keep a config: flash the new firmware to save one."
        elif not ready:
            hint = "Stop the motor and turn the driver off to change the config."
        else:
            hint = ("Save to board keeps it there, also after a reset. Use without saving "
                    "tries it until the next reset.")
        self.hint.configure(text=hint)

    def close(self):
        self.app.editor = None
        self.window.destroy()


class App:
    def __init__(self, root, port=None, config_path=None):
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
        self.early_log = []  # messages from before the log exists
        self.clamped = []    # jog settings read_settings() lowered to the config's limits
        self.config_arg = config_path  # --config: use this file, not the Pico's config
        # The board's name from params: its pin rules, and whether it runs G-code itself.
        # Before connecting, the last one seen.
        last_board = self._load_config().get("board")
        self.board = last_board if last_board in machine.BOARDS else "pico2"
        self.board_gcode = False
        self.pico_config = None  # the Pico's saved text, "" if none, False if it can't save one
        self.editor = None       # a ConfigEditor while its window is open
        self.machine_path, self.machine, self.machine_text, self.machine_source = \
            self._load_machine(config_path)
        saved = self._load_config().get("gcode")
        saved = saved if isinstance(saved, dict) else {}
        self.cores = tk.StringVar(value="2" if saved.get("cores") == 2 else "1")
        self.x_only = tk.BooleanVar(value=False)
        self.test_run = tk.BooleanVar(value=False)
        self.move_axis = tk.StringVar(value="X")
        self.target_var = tk.StringVar(value=port or "")
        self.cord_mm = tk.StringVar(value="10")
        self.pen_us_var = tk.StringVar(value="1500")
        self._build()
        for text in self.early_log:
            self.log(text)
        # Keep this size: otherwise Tk resizes the window to fit every change of text.
        # Rows with weight (the log and the G-code editor) take up any difference.
        root.update_idletasks()
        root.geometry(f"{root.winfo_reqwidth()}x{root.winfo_reqheight()}")
        root.protocol("WM_DELETE_WINDOW", lambda: self.begin_shutdown(root.destroy))
        # A tick left waiting after the window closes would call a deleted command.
        root.bind("<Destroy>", lambda event: event.widget is root and root.after_cancel(self.tick_id),
                  add="+")
        root.bind("<Escape>", lambda _event: self.abort())
        self.tick_id = None
        self._refresh()
        self._tick()
        self.connect()

    # ---- the machine: drivers, pins and microstepping, from its config file ----

    @property
    def steps_per_turn(self):
        return self.machine.x.steps_per_turn

    @property
    def xy(self):
        return self.machine.xy

    @property
    def y_steps_per_turn(self):
        return self.machine.y.steps_per_turn if self.machine.y else 1

    def axis_steps_per_turn(self, axis):
        return self.y_steps_per_turn if axis == "Y" else self.steps_per_turn

    def to_pico(self, name, value):
        return value * self.steps_per_turn / 60 if name in RPM_SETTINGS else value

    def from_pico(self, name, value):
        return value * 60 / self.steps_per_turn if name in RPM_SETTINGS else value

    def _load_config(self):
        try:
            config = json.loads(CONFIG.read_text())
        except (OSError, ValueError):
            return {}
        return config if isinstance(config, dict) else {}

    def _load_machine(self, path):
        """(path, machine, text, source). Source is "file", "pico" (saved on the Pico, as last
        read from it) or "edited" (sent but not saved). The given file, else the last config
        used, else an example. Never fails."""
        saved = self._load_config()
        text = saved.get("machine_text")
        if not path and saved.get("machine_source") in ("pico", "edited") and isinstance(text, str):
            try:
                return None, machine.parse(text, "the last config", self.board), text, saved["machine_source"]
            except machine.ConfigError as error:
                self.early_log.append(str(error))
        candidates = [Path(path)] if path else []
        if isinstance(saved.get("machine"), str):
            candidates.append(Path(saved["machine"]))
        elif saved.get("driver") in OLD_DRIVERS:  # from before config files
            name = "xy-byj.cfg" if saved.get("y_driver") else OLD_DRIVERS[saved["driver"]]
            candidates.append(machine.CONFIG_DIR / name)
            self.early_log.append(f"Drivers and pins now come from a config file: using {name}. "
                                  "Check its microsteps against the switches.")
        candidates.append(machine.CONFIG_DIR / "a4988.cfg")
        for candidate in candidates:
            try:
                return candidate, machine.load(candidate, self.board), candidate.read_text(), "file"
            except (machine.ConfigError, OSError) as error:
                self.early_log.append(str(error))
        fallback = machine.Stepper("x", "a4988", 200, 4, step=machine.Pin(3), dir=machine.Pin(4),
                                   enable=machine.Pin(2, True))
        return Path("built-in.cfg"), machine.Machine("built-in", fallback), "", "file"

    def machine_label(self):
        if self.machine_source == "file":
            return f"{self.machine_path.name}, not saved"
        if self.machine_source == "edited":
            return "Edited, not saved"
        if self.link and self.pico_config == self.machine_text:
            return "Saved on the board"
        return "From the board (last read)"

    def can_change_machine(self):
        """Wiring and switches should only change while stopped with the driver off."""
        s = self.status
        return bool(self.link and self.link.synced and s and not self.shutdown and not s["moving"]
                    and not s["enabled"] and self.move_token is None and self.gcode_run is None)

    def _save_config(self):
        config = self._load_config()
        for old in ("driver", "coil_steps", "microsteps", "y_driver"):
            config.pop(old, None)
        if self.machine_source == "file":
            config["machine"] = str(self.machine_path)
        else:
            config.pop("machine", None)
        config["machine_source"], config["machine_text"] = self.machine_source, self.machine_text
        config["gcode"] = {"cores": int(self.cores.get())}
        config["board"] = self.board
        try:
            CONFIG.parent.mkdir(parents=True, exist_ok=True)
            CONFIG.write_text(json.dumps(config) + "\n")
        except OSError as error:
            self.log(f"Could not save the settings: {error}")

    def change_machine(self, path):
        """Uses a config file without saving it on the Pico. True if it did."""
        if not self.can_change_machine():
            self.log("Stop the motor and turn the driver off before changing the machine.")
            return False
        path = Path(path)
        try:
            new, text = machine.load(path, self.board), path.read_text()
        except (machine.ConfigError, OSError) as error:
            self.log(str(error))
            return False
        self._set_machine(new, text, "file", path)
        return True

    def try_config(self, text):
        """Uses an edited config without saving it on the Pico. True if it did."""
        if not self.can_change_machine():
            return False
        self._set_machine(machine.parse(text, "config", self.board), text, "edited")
        return True

    def save_to_pico(self, text, done=None):
        """Saves a checked config on the Pico, which also starts using it. done(reply)."""
        new = machine.parse(text, "config", self.board)
        lines = config_lines(text)
        if not self.can_change_machine() or self.pico_config is False:
            return False
        self.send("cfg begin", quiet=True)
        for line in lines:
            self.send(f"cfg + {line}", quiet=True)

        def saved(reply):
            if reply.get("type") == "params":
                self.pico_config = text
                self._set_machine(new, text, "pico", send=False)
                self.log("Saved on the board. It uses this config from now on, also after a reset.")
            if done:
                done(reply)

        self.send(f"cfg save {new.words()}", saved)
        return True

    def _set_machine(self, new, text, source, path=None, send=True):
        old = self.steps_per_turn
        self.machine, self.machine_text, self.machine_source = new, text, source
        self.machine_path = path
        if send:
            self.send(new.command())
        axes = f"X: {new.x.describe()}." + (f" Y: {new.y.describe()}." if new.y else "")
        name = path.name if path else "saved on the board" if source == "pico" else "edited"
        self.log(f"Machine ({name}). {axes} RPM and RPM/s are unchanged. Microstepping must "
                 "match the switches. Click Zero position.")
        self._show_axes()
        self._steps_per_turn_changed(old)

    def open_editor(self):
        if self.editor:
            self.editor.window.lift()
        else:
            self.editor = ConfigEditor(self)

    def _show_axes(self):
        """Shows the Y rows only in X/Y mode, and names X when there are two."""
        for widget in self.y_widgets:
            if self.xy:
                widget.grid()
            else:
                widget.grid_remove()
        self.x_label.configure(text="X" if self.xy else "Motor")
        self.axis_label.configure(text="Axis" if self.xy else "")
        for name, label, y_row in GCODE_LIMITS:
            self.gcode_labels[name].configure(text=X_LABELS.get(name, label) if self.xy else label)
            if y_row:
                for widget in (self.gcode_labels[name], self.gcode_boxes[name], self.gcode_rates[name]):
                    if self.xy:
                        widget.grid()
                    else:
                        widget.grid_remove()
        self.gcode_panel.configure(text="G-code (X and Y)" if self.xy else "G-code (X axis)")
        self.x_only_box.configure(text=("X/Y only: skip other axes, M codes and $ commands" if self.xy
                                        else "X only: skip other axes, M codes and $ commands"))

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
        self.target_box = ttk.Combobox(top, textvariable=self.target_var, width=22,
                                       values=("", "ws://motion.local/ws"))
        self.target_box.grid(row=0, column=1, padx=(6, 6))
        self.connect_button = button(top, "Connect", self.toggle_connection)
        self.connect_button.grid(row=0, column=2)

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
        ttk.Label(settings, text="Machine").grid(row=row, column=0, sticky="w", pady=2)
        # Across two columns, so it never widens the spinboxes' column.
        machine_row = ttk.Frame(settings)
        machine_row.grid(row=row, column=1, columnspan=2, padx=8, sticky="ew")
        machine_row.columnconfigure(0, weight=1)
        self.machine_name = ttk.Label(machine_row)
        self.machine_name.grid(row=0, column=0, sticky="w")
        self.edit_button = button(machine_row, "Edit config…", self.open_editor)
        self.edit_button.grid(row=0, column=1, sticky="e")
        row += 1
        self.x_label = ttk.Label(settings, text="X")
        self.x_label.grid(row=row, column=0, sticky="nw", pady=2)
        # Fixed widths, so a new config file never resizes the window.
        self.x_summary = ttk.Label(settings, width=58)
        self.x_summary.grid(row=row, column=1, columnspan=2, padx=8, sticky="w")
        row += 1
        y_label = ttk.Label(settings, text="Y")
        y_label.grid(row=row, column=0, sticky="nw", pady=2)
        self.y_summary = ttk.Label(settings, width=58)
        self.y_summary.grid(row=row, column=1, columnspan=2, padx=8, sticky="w")
        self.y_widgets = [y_label, self.y_summary]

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
        self.hold_button = button(move, "Hold (pause)", self.toggle_hold)
        self.hold_button.grid(row=3, column=0, sticky="ew", padx=(0, 4), pady=(6, 0))
        self.home_button = button(move, "Go Home (0, 0)", self.go_home)
        self.home_button.grid(row=3, column=1, sticky="ew", padx=(4, 0), pady=(6, 0))

        bottom = ttk.Frame(main)
        bottom.grid(sticky="nsew")
        bottom.columnconfigure((0, 1, 2), weight=1, uniform="bottom")
        self.enable_button = button(bottom, "Enable driver", self.enable)
        self.disable_button = button(bottom, "Disable driver", lambda: self.send("disable"))
        self.zero_button = button(bottom, "Zero position", lambda: self.send("zero"))
        for column, widget in enumerate((self.enable_button, self.disable_button, self.zero_button)):
            widget.grid(row=0, column=column, sticky="ew", padx=2)
        # A pen servo ([pen] in the config): the board says "pen" in its status.
        self.pen_up_button = button(bottom, "Pen up", lambda: self.send("pen up"))
        self.pen_down_button = button(bottom, "Pen down", lambda: self.send("pen down"))
        pen_us_box = ttk.Frame(bottom)
        ttk.Entry(pen_us_box, textvariable=self.pen_us_var, width=6).grid(row=0, column=0, padx=(0, 4))
        self.pen_us_button = button(pen_us_box, "Set µs", self.set_pen_us)
        self.pen_us_button.grid(row=0, column=1, sticky="ew")
        pen_us_box.columnconfigure(1, weight=1)
        self.pen_up_button.grid(row=1, column=0, sticky="ew", padx=2, pady=(4, 0))
        self.pen_down_button.grid(row=1, column=1, sticky="ew", padx=2, pady=(4, 0))
        pen_us_box.grid(row=1, column=2, sticky="ew", padx=2, pady=(4, 0))

        # Raw per-cord calibration jog (Motion Protocol v1 `cord L R SPEED`).
        cord_row = ttk.Frame(bottom)
        cord_row.grid(row=2, column=0, columnspan=3, sticky="ew", pady=(6, 0))
        ttk.Label(cord_row, text="Cord (mm)").grid(row=0, column=0, padx=(2, 4))
        ttk.Entry(cord_row, textvariable=self.cord_mm, width=5).grid(row=0, column=1, padx=(0, 4))
        self.cord_buttons = [
            button(cord_row, "L −", lambda: self.jog_cord(-1, 0)),
            button(cord_row, "L +", lambda: self.jog_cord(1, 0)),
            button(cord_row, "R −", lambda: self.jog_cord(0, -1)),
            button(cord_row, "R +", lambda: self.jog_cord(0, 1)),
        ]
        for idx, b in enumerate(self.cord_buttons, 2):
            cord_row.columnconfigure(idx, weight=1)
            b.grid(row=0, column=idx, sticky="ew", padx=2)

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
        # From the machine config: change them with Edit config….
        self.gcode_rates, self.gcode_labels, self.gcode_boxes = {}, {}, {}
        for row, (name, label, _y_row) in enumerate(GCODE_LIMITS):
            self.gcode_labels[name] = ttk.Label(limits, text=label)
            self.gcode_labels[name].grid(row=row, column=0, sticky="w", pady=2)
            self.gcode_boxes[name] = ttk.Label(limits, width=12)
            self.gcode_boxes[name].grid(row=row, column=1, padx=8, sticky="w")
            self.gcode_rates[name] = ttk.Label(limits)
            self.gcode_rates[name].grid(row=row, column=2, sticky="w")
        self._show_gcode_limits()
        row = len(GCODE_LIMITS)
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
                                           to=max(1, math.floor(self.from_pico(name, high))))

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
        allow(self.target_box, not self.link and not self.shutdown)
        allow(self.enable_button, idle and not s["enabled"])
        allow(self.disable_button, idle and s["enabled"])
        allow(self.zero_button, idle)
        has_pen = bool(s) and s.get("pen", "none") != "none"
        allow(self.pen_up_button, idle and has_pen)
        allow(self.pen_down_button, idle and has_pen)
        allow(self.pen_us_button, idle and has_pen)
        is_v1 = self.board == "esp32"
        held = bool(s and s.get("held"))
        self.hold_button.configure(text="Resume" if held else "Hold (pause)")
        allow(self.hold_button, ready and is_v1 and (bool(self.gcode_run) or held))
        allow(self.home_button, idle and is_v1 and (s["enabled"] or s["dry"]))
        for b in self.cord_buttons:
            allow(b, idle and is_v1 and self.xy and (s["enabled"] or s["dry"]))
        self.machine_name.configure(text=self.machine_label())
        if self.editor:
            self.editor.refresh()
        self.x_summary.configure(text=self.machine.x.summary())
        self.y_summary.configure(text=self.machine.y.summary() if self.machine.y else "")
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
        mm = f"   •   X{turns * self.machine.x.rotation_distance:,.3f} mm"
        if s.get("axes") == "xy" and "position_y" in s:
            y_turns = s["position_y"] / self.y_steps_per_turn
            y_mm = (f"   •   Y{y_turns * self.machine.y.rotation_distance:,.3f} mm"
                    if self.machine.y else "")
            self.position_title.configure(text="X position (microsteps)")
            self.speed_title.configure(text="Y position (microsteps)")
            self.position.configure(text=f"{s['position']:,}")
            self.speed.configure(text=f"{s['position_y']:,}")
            self.turns.configure(text=f"{turns:,.3f} turns{mm}")
            self.step_rate.configure(text=f"{y_turns:,.3f} turns{y_mm}")
            parts = []
            if "xy" in s:
                parts.append(f"XY ({s['xy'][0]:.2f}, {s['xy'][1]:.2f}) mm")
            if "cords" in s and self.machine.wall:
                parts.append(f"Cords ({s['cords'][0]:+.2f}, {s['cords'][1]:+.2f}) mm")
            if s.get("pen_us"):
                parts.append(f"Pen {s.get('pen', '')} ({s['pen_us']} µs)")
            parts.append(f"Late: {s['late_steps']:,}")
            self.queue_label.configure(text="   •   ".join(parts))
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
        port = self.target_var.get().strip() or self.fixed_port
        if not port:
            found = [p for p in list_ports.comports() if p.vid in BOARD_USB_IDS]
            if len(found) != 1:
                self.log(f"Found several boards, choose one with --port: {', '.join(p.device for p in found)}"
                         if found else "No board found. Plug it in or pick ws://motion.local/ws, then click Connect.")
                return
            port = found[0].device
        pico = (not port.startswith("ws://")
                and next((p.vid == PICO_USB_ID for p in list_ports.comports() if p.device == port), True))
        try:
            self.link = Link(port, pico)
        except (OSError, serial.SerialException) as error:
            self.log(f"Can't open {port}. [{error}]")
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
        if self.link and not self.link.synced:
            self.link.resync()
        if self.link and self.link.timed_out():
            self.connection_lost("no reply")
        elif (self.link and self.link.synced and not self.shutdown
              and time.monotonic() - self.last_poll >
              (RUN_POLL_MS if self.gcode_run else POLL_MS) / 1000):
            self.last_poll = time.monotonic()
            if not any(command == "status" for command, *_ in self.link.pending):
                self.send("status", quiet=True)
        try:
            self.tick_id = self.root.after(30, self._tick)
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
        if kind == "telemetry_status":  # pushed status event
            self.status = m
            self._gcode_room(m)
            if self.root_alive():
                self._refresh()
            return
        if kind in ("hello", "stopped", "wifi_event"):  # unsolicited protocol events
            if kind == "wifi_event":
                self.log(f"WiFi: {m.get('event')} {m.get('ip', '')}".strip())
            return
        if kind == "ack":  # C1 binary batch ACK (unsolicited)
            self._c1_ack(m)
            if self.root_alive():
                self._refresh()
            return
        if kind in ("gcode_done", "stream_done"):  # sent on its own, not as a reply
            self._board_done(m)
            if self.root_alive():
                self._refresh()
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
            if "machine" not in m:
                self.log("This Pico's firmware doesn't take config files. Flash the new firmware.")
                return
            self._board_seen(m.get("board"))
            self.send("cfg", lambda reply: self._pico_config_read(reply, m["machine"]), quiet=True)

    def _board_seen(self, board):
        """Firmware that names its board runs G-code itself, and the board sets the pins."""
        self.board_gcode = board is not None
        if not board or board == self.board:
            return
        if board not in machine.BOARDS:
            self.log(f"This dashboard doesn't know the board '{board}'. Pins are checked as for the {self.board}.")
            return
        self.board = board
        self._save_config()
        try:
            machine.parse(self.machine_text, "the config", board)
        except machine.ConfigError as error:
            self.log(f"{error} Fix it with Edit config….")

    def _pico_config_read(self, reply, running):
        """Uses the config saved on the Pico. Otherwise sends ours, as a Pico without one
        starts with the A4988 on GP2-GP4. running: the `axes` words the Pico is using."""
        use_ours = True
        if reply.get("type") != "cfg":
            self.pico_config = False
            self.log("This Pico's firmware can't keep a config. Flash the new firmware to save "
                     "one on it.")
        elif not reply["saved"]:
            self.pico_config = ""
            self.log(f"Nothing is saved on this board yet. Using {self.machine_label().split(',')[0]}: "
                     "click Edit config…, then Save to board to keep it there.")
        else:
            self.pico_config = text = reply["text"]
            try:
                new = machine.parse(text, "the board's config", self.board)
            except machine.ConfigError as error:
                self.log(f"{error} Fix it with Edit config….")
                new = None
            if new and self.config_arg:
                self.log(f"Using {Path(self.config_arg).name} (--config), not the config saved "
                         "on the board.")
            elif new:
                use_ours = False
                if text != self.machine_text or self.machine_source != "pico":
                    self._set_machine(new, text, "pico", send=new.words() != running)
                elif new.words() != running:
                    self.send(new.command())
        if use_ours:
            if self.machine_source == "pico":  # read from a Pico, but not this one's now
                self.machine_source = "edited"
                self._save_config()
            if running != self.machine.words():
                self.send(self.machine.command())

    # ---- actions ----

    def enable(self):
        if self.status and self.status["dry"]:
            self.send("dry off")
        self.dry_by_us = False
        self.send("enable")

    def jog_limit(self, name, axis="X"):
        """The config's most for a jog setting, in that axis's microsteps: its max_velocity
        for speeds, and max_accel (the printer's, or the axis's own if lower)."""
        stepper = self.machine.y if axis == "Y" and self.machine.y else self.machine.x
        per_mm = stepper.steps_per_mm
        if name == "accel":
            own = stepper.max_accel or math.inf
            return min(self.machine.max_accel, own) * per_mm
        return self.machine.axis_velocity(stepper) * per_mm

    def _clamp_jog(self, name, rpm, axis="X"):
        """A jog setting (RPM or RPM/s), no higher than the config allows, as G-code is
        slowed to it. Notes each clamp in self.clamped for the log."""
        stepper = self.machine.y if axis == "Y" and self.machine.y else self.machine.x
        most = self.jog_limit(name, axis) * 60 / stepper.steps_per_turn
        if rpm <= most * (1 + 1e-9):
            return rpm
        option = "max_accel" if name == "accel" else "max_velocity"
        unit = "RPM/s" if name == "accel" else "RPM"
        what = "Accelerating" if name == "accel" else "Starting" if name == "start" else "Jogging"
        self.clamped.append(f"{what} at {most:,.4g} {unit}{f' for {axis}' if self.xy else ''}, "
                            f"the config's {option} ({rpm:,.4g} {unit} set)")
        return most

    def read_settings(self, names=None):
        """Return the settings in the Pico's units, or raise ValueError with a message.
        Speeds over the config's limits come back clamped to them (see self.clamped)."""
        self.clamped = []
        values = {}
        for name, label, low, high, _step in SETTINGS:
            if names and name not in names:
                continue
            try:
                value = self.to_pico(name, float(self.vars[name].get()))
            except ValueError:
                raise ValueError(f"{label}: enter a number") from None
            if not low <= value <= high:  # also rejects nan
                where = f" at {self.machine.x.stepping}" if name in RPM_SETTINGS else ""
                raise ValueError(f"{label}: must be between {self.from_pico(name, low):,.10g} "
                                 f"and {self.from_pico(name, high):,.10g}{where}")
            if name in RPM_SETTINGS and not self.xy:  # X/Y jogs clamp for their own axis
                value = self.to_pico(name, self._clamp_jog(name, self.from_pico(name, value)))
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
        for note in self.clamped:
            self.log(note)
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
        """One axis as a joined move. Speeds are along the path in X microsteps, one Y
        microstep counting as `weight`, as for G-code, so the board can check the config."""
        axis = self.move_axis.get()
        per_rpm = self.axis_steps_per_turn(axis) / 60
        weight = gcode.weight(self.machine.x.steps_per_mm, self.machine.y.steps_per_mm)
        scale = weight if axis == "Y" else 1.0
        try:
            _values, steps = self.read_inputs(direction)
            limit = self.read_settings(("limit_us",))["limit_us"]
            rpm, rpm_s = float(self.vars["speed"].get()), float(self.vars["accel"].get())
            speed, accel = rpm * per_rpm, rpm_s * per_rpm
            if not 1 <= speed <= 150000 or not 1 <= accel <= 2000000:
                raise ValueError(f"{axis}: speed must be 1-150,000 microsteps/s and acceleration "
                                 "1-2,000,000 microsteps/s²")
            self.clamped = []
            rpm, rpm_s = self._clamp_jog("speed", rpm, axis), self._clamp_jog("accel", rpm_s, axis)
            speed, accel = rpm * per_rpm * scale, rpm_s * per_rpm * scale
            for note in self.clamped:
                self.log(note)
            if abs(steps) > 8_000_000:
                raise ValueError("Distance: at most 8,000,000 microsteps in X/Y mode")
        except ValueError as error:
            self.log(str(error))
            return
        move = f"{steps} 0" if axis == "X" else f"0 {steps}"
        token = self.move_token = object()
        commands = [(f"set limit_us {limit:.10g}", "params"), (f"set queue_us {FIXED_SETTINGS['queue_us']}", "params"),
                    (f"join begin {accel:.10g} {weight:.10g}", "joined"), (f"j {move} {speed:.10g}", "joined"),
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

    def toggle_hold(self):
        if self.status and self.status.get("held"):
            self.send("resume")
        else:
            self.send("hold")

    def go_home(self):
        speed = min(self.machine.max_velocity, 20.0)
        self.send(f"jog 0 0 {speed:.6g} abs")

    def set_pen_us(self):
        try:
            us = int(float(self.pen_us_var.get()))
        except ValueError:
            self.log("Pen µs must be a number (400..2600)")
            return
        self.send(f"pen {us}")

    def jog_cord(self, left_dir, right_dir):
        try:
            mm = abs(float(self.cord_mm.get()))
            if mm <= 0:
                raise ValueError
        except ValueError:
            self.log("Cord jog distance must be a positive number (mm)")
            return
        speed = min(self.machine.max_velocity, 15.0)
        self.send(f"cord {left_dir * mm:.6g} {right_dir * mm:.6g} {speed:.6g}")

    # ---- G-code ----

    def read_limits(self):
        """The G-code limits from the machine config, in mm, or raise ValueError with a
        message if the Pico can't reach them."""
        m = self.machine
        values = dict(max_velocity=m.axis_velocity(m.x), max_accel=m.accel,
                      rotation_distance=m.x.rotation_distance, path_speed=m.max_velocity,
                      corner=m.square_corner_velocity)
        values["max_speed"] = values["max_velocity"]  # mm/s for X
        axes = [("X", m.x)]
        if m.y:
            values.update(y_max_velocity=m.axis_velocity(m.y), y_rotation_distance=m.y.rotation_distance)
            values["y_max_speed"] = values["y_max_velocity"]
            axes.append(("Y", m.y))
        for name, stepper in axes:
            per_mm = stepper.steps_per_mm
            if m.axis_velocity(stepper) * per_mm < 1:
                raise ValueError(f"{name}'s max_velocity is under 1 microstep/s. Raise it with Edit config….")
            if m.accel * per_mm > gcode.PICO_MAX_ACCEL:
                raise ValueError(f"max_accel is too high for {name} on the Pico: at most "
                                 f"{gcode.PICO_MAX_ACCEL / per_mm:,.6g} mm/s² at {stepper.stepping}.")
            if m.accel * per_mm < 1:
                raise ValueError(f"max_accel is under 1 microstep/s² for {name}. Raise it with Edit config….")
        return values

    def _show_gcode_limits(self):
        try:
            limits = self.read_limits()
        except ValueError:
            for label in (*self.gcode_rates.values(), *self.gcode_boxes.values()):
                label.configure(text="")
            return
        m = self.machine
        per_mm = m.x.steps_per_mm
        fastest = min(limits["max_velocity"] * per_mm, gcode.PICO_MAX_SPEED)
        self.gcode_boxes["max_velocity"].configure(text=f"{fastest / per_mm:,.6g} mm/s")
        self.gcode_rates["max_velocity"].configure(
            text=f"{fastest:,.0f} µsteps/s  (F{fastest / per_mm * 60:,.0f})")
        self.gcode_boxes["max_accel"].configure(text=f"{limits['max_accel']:,.6g} mm/s²")
        self.gcode_rates["max_accel"].configure(text=f"{limits['max_accel'] * per_mm:,.0f} µsteps/s²")
        self.gcode_boxes["rotation_distance"].configure(text=f"{m.x.rotation_distance:,.6g} mm")
        self.gcode_rates["rotation_distance"].configure(text=f"{per_mm:,.2f} microsteps/mm")
        if m.y:
            y_per_mm = m.y.steps_per_mm
            fastest = min(limits["y_max_velocity"] * y_per_mm, gcode.PICO_MAX_SPEED)
            self.gcode_boxes["y_max_velocity"].configure(text=f"{fastest / y_per_mm:,.6g} mm/s")
            self.gcode_rates["y_max_velocity"].configure(
                text=f"{fastest:,.0f} µsteps/s  (F{fastest / y_per_mm * 60:,.0f})")
            self.gcode_boxes["y_rotation_distance"].configure(text=f"{m.y.rotation_distance:,.6g} mm")
            self.gcode_rates["y_rotation_distance"].configure(text=f"{y_per_mm:,.2f} microsteps/mm")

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
        per_mm = self.machine.x.steps_per_mm
        y_per_mm = self.machine.y.steps_per_mm if self.xy else 1
        y = (y_per_mm, limits["y_max_speed"], position_y) if self.xy else None
        wall = self.machine.wall
        kinematics = gcode.WallPlotter(wall.left, wall.right, wall.segment) if wall and self.xy else None
        pen_down = bool(self.status) and self.status.get("pen") == "down"
        program = gcode.parse(self.gcode_text.get("1.0", "end-1c"), per_mm, limits["max_speed"],
                              position, self.x_only.get(), y, limits["path_speed"], kinematics=kinematics,
                              max_segments=BOARD_MAX_SEGMENTS if kinematics else None,
                              pen=self.machine.pen is not None, pen_down=pen_down)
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
                                      limits["corner"] * per_mm)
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
                     f"About {seconds:,.1f} s, up to {top / per_mm:,.1f} mm/s"]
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
        if not self.board_gcode and (self.machine.wall or any(job.pen for job in program.jobs)):
            self._end_gcode(run, "Not started: a wall plotter or a pen needs a board that runs G-code "
                                 "itself. Update its firmware.")
            return
        run.program = program
        per_mm = self.machine.x.steps_per_mm
        run.accel = limits["max_accel"] * per_mm
        run.weight = gcode.weight(per_mm, self.machine.y.steps_per_mm) if self.xy else 1.0
        try:
            settings = self.read_settings(("limit_us",))
        except ValueError as error:
            self._end_gcode(run, f"Not started: {error}")
            return
        commands = [f"set {name} {value:.10g}" for name, value in settings.items()]
        commands.append(f"set cores {self.cores.get()}")
        if run.xy:
            commands.append(f"set corner {limits['corner'] * per_mm:.10g}")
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
                if self.board_gcode:
                    self._start_board(run)
                else:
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

    # ---- G-code run by the board: it parses each line itself ----

    def _start_board(self, run):
        if self.gcode_run is not run:
            return
        run.board = True
        text = self.gcode_text.get("1.0", "end-1c")
        if self.board == "esp32" and not self.x_only.get():
            # Motion Protocol v1: compile to C1 Binary Cartesian batches (CRC32 + credit ACKs).
            xy = tuple(self.status.get("xy", (0.0, 0.0))) if self.status else (0.0, 0.0)
            pen_down = bool(self.status and self.status.get("pen") == "down")
            try:
                ops = ml.gcode_to_c1_ops(text, start_xy=xy, start_pen_down=pen_down)
            except ValueError as err:
                self._end_gcode(run, f"Not started: {err}")
                return
            run.c1 = True
            run.batches = ml.batch_c1_ops(ops)
            run.c1_total_ops = len(ops)
            run.c1_acked_ops = 0
            run.in_flight = {}
            run.next = 0
            run.state = "moving"
            if not run.batches:
                self._end_gcode(run, "Finished" + (" the test run" if run.test else ""))
                return
            self.send("stream begin", lambda m: self._c1_started(run, m))
            return
        run.lines = [line.rstrip("\r") for line in text.split("\n")]
        # The board ends the program at M2 or M30 and refuses lines after it, as G-code ignores them.
        if run.program.end_line:
            run.lines = run.lines[:run.program.end_line]
        long = next((n for n, line in enumerate(run.lines, 1) if len(line.encode()) > BOARD_LINE), None)
        if long:
            self._end_gcode(run, f"Not started: line {long} is longer than {BOARD_LINE} characters")
            return
        run.next = run.outstanding = 0
        run.state = "moving"
        begin = "gcode begin xonly" if self.x_only.get() else "gcode begin"
        self.send(begin, lambda m: self._board_started(run, m))

    def _c1_started(self, run, m):
        if self.gcode_run is not run:
            return
        if m.get("type") != "stream":
            self._end_gcode(run, f"Not started: {m.get('message')}")
            return
        run.room = m["room"]
        self._send_c1_batches(run)

    def _send_c1_batches(self, run):
        if self.gcode_run is not run or run.stopping or run.ended:
            return
        while (run.next < len(run.batches) and len(run.in_flight) < 2
               and (not run.in_flight or run.room >= 160)):
            seq = (run.next + 1) & 0xFFFF
            is_last = run.next == len(run.batches) - 1
            frame = ml.pack_c1_frame(seq, run.batches[run.next], end=is_last)
            try:
                self.link.send_binary(frame)
            except (OSError, serial.SerialException) as error:
                self.connection_lost(error)
                return
            run.in_flight[seq] = run.next + 1
            run.next += 1
            if is_last:
                run.ended = True
        self.gcode_progress.configure(
            text=f"C1 stream: batch {run.next}/{len(run.batches)} ({run.c1_acked_ops}/{run.c1_total_ops} ops)")

    def _c1_ack(self, m):
        run = self.gcode_run
        if not run or not run.c1:
            return
        seq = m.get("seq")
        run.in_flight.pop(seq, None)
        if "error" in m:
            if not run.stopping:
                self.log(f"C1 batch {seq}: {m['error']}")
                self._fail_gcode(run, {"message": m["error"]})
            return
        run.room = m.get("room", run.room)
        run.c1_acked_ops = m.get("ops", run.c1_acked_ops)
        self._send_c1_batches(run)

    def _board_started(self, run, m):
        if self.gcode_run is not run:
            return
        if m["type"] != "gcode":
            self._end_gcode(run, f"Not started: {m.get('message')}")
            return
        run.room = m["room"]
        self._send_board_lines(run)

    def _send_board_lines(self, run):
        """Sends lines while the board surely has room: it takes a line only with
        BOARD_LINE_ROOM moves free, and a Cartesian line makes at most one move (a wall
        plotter's makes up to BOARD_MAX_SEGMENTS, so it waits for each reply)."""
        if self.gcode_run is not run or run.stopping or run.ended:
            return
        # A wall plotter's line can make up to BOARD_MAX_SEGMENTS moves, so send one at a time.
        in_flight = 1 if self.machine.wall else BOARD_IN_FLIGHT
        while (run.next < len(run.lines) and run.outstanding < in_flight
               and run.room - run.outstanding - 1 >= BOARD_LINE_ROOM):
            index = run.next
            if not self.send(f"g {run.lines[index]}", lambda m, i=index: self._board_line_answered(run, i, m),
                             quiet=True):
                return
            run.next += 1
            run.outstanding += 1
        if run.next == len(run.lines) and not run.outstanding:
            run.ended = True
            self.send("gcode end", quiet=True)
        self.gcode_progress.configure(text=f"Sent {run.next:,} of {len(run.lines):,} lines")

    def _board_line_answered(self, run, index, m):
        if self.gcode_run is not run:
            return
        run.outstanding -= 1
        if m["type"] in ("gcode", "busy"):
            run.room = m["room"]
        if m["type"] == "busy":
            if run.next != index + 1 or run.outstanding:  # a later line went ahead of it
                self._fail_gcode(run, {"message": "lines went out of order"})
                return
            run.next = index  # send it again once there's room
        elif m["type"] != "gcode":
            if not run.stopping:
                self.log(f"Line {index + 1}: {m.get('message')}")
                self._fail_gcode(run, m)
            return
        self._send_board_lines(run)

    def _board_done(self, m):
        run = self.gcode_run
        if not run or not run.board:
            return
        if m["result"] == "complete":
            self._end_gcode(run, "Finished" + (" the test run" if run.test else ""))
        else:
            message = m.get("message") or m["result"]
            self._end_gcode(run, "Stopped" if message == "stopped" else f"Stopped: {message}")

    def _gcode_room(self, m):
        run = self.gcode_run
        if run and run.board:
            if run.state == "moving" and "gcode_room" in m:
                if run.c1:
                    run.room = m["gcode_room"]
                    self._send_c1_batches(run)
                elif not run.outstanding:
                    run.room = m["gcode_room"]
                    self._send_board_lines(run)
            return
        if run and run.state == "moving" and m.get("joined") and not run.ended:
            run.free = m["free_moves"]
            self._send_moves(run)

    def _gcode_finished(self, m):
        run = self.gcode_run
        if not run or run.state != "moving" or run.board:
            return  # a board run ends with gcode_done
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
    parser.add_argument("--port", help="serial port or ws://motion.local/ws (default: auto USB)")
    parser.add_argument("--config", help="use this machine config file, not the one saved on the board")
    parser.add_argument("--scale", type=float, help="make the window bigger, e.g. 1.5")
    args = parser.parse_args()
    root = tk.Tk()
    if args.scale:
        root.tk.call("tk", "scaling", float(root.tk.call("tk", "scaling")) * args.scale)
    App(root, args.port, args.config)
    root.mainloop()


if __name__ == "__main__":
    main()
