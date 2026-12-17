#!/usr/bin/env python3
"""WiFi soak test: streams the wall-plotter drawings over and over through ws:// or tcp://,
polling status at 10 Hz, for MINUTES. Logs every 10 s (lines, errors, longest gap with no
data, a ping); stops at the first gap of over 8 s and pings for 30 s more. Runs the motors
(or none, if unplugged): ask first.

  python3 host/tests/wifi_soak.py ws://motion.local/ws 10

Results: docs/notes/history.md; the open problem: boards/esp32/README.md, "WiFi"."""
import os
import subprocess
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "host"))
from grbl_send import GrblLink

port = sys.argv[1]
minutes = float(sys.argv[2])
drawings = sorted((ROOT / "machines/wall-plotter/gcode").glob("*.gcode"))
start = time.monotonic()
last_rx = [time.monotonic()]
max_gap = [0.0]
stats = {"lines": 0, "runs": 0, "errors": 0}

link = GrblLink(port)
read = link.channel.read


def counted():
    data = read()
    if data:
        now = time.monotonic()
        max_gap[0] = max(max_gap[0], now - last_rx[0])
        last_rx[0] = now
    return data


link.channel.read = counted


def ping():
    r = subprocess.run(["ping", "-c", "1", "-W", "1", "motion.local"], capture_output=True, text=True)
    for word in r.stdout.split():
        if word.startswith("time="):
            return word[5:] + " ms"
    return "lost"


def watch():
    last_log = time.monotonic()
    while True:
        time.sleep(0.5)
        now = time.monotonic()
        if now - last_rx[0] > 8:
            print(f"STALL at {now - start:.0f} s: no data for {now - last_rx[0]:.1f} s; ping {ping()}", flush=True)
            for _ in range(6):
                time.sleep(5)
                print(f"  +{time.monotonic() - start:.0f} s ping {ping()}", flush=True)
            os._exit(1)
        if now - last_log >= 10:
            last_log = now
            print(f"{now - start:5.0f} s  lines {stats['lines']}  runs {stats['runs']}  errors {stats['errors']}"
                  f"  worst gap {max_gap[0]:.2f} s  ping {ping()}", flush=True)
        if now - start > minutes * 60:
            print(f"PASS: {minutes:g} min, lines {stats['lines']}, errors {stats['errors']}, worst gap {max_gap[0]:.2f} s",
                  flush=True)
            os._exit(0)


threading.Thread(target=watch, daemon=True).start()
while True:
    for path in drawings:
        lines = [l.strip() for l in path.read_text().splitlines() if l.strip() and not l.startswith(";")]
        errors = link.stream(lines, poll=0.1)
        stats["lines"] += len(lines)
        stats["errors"] += len(errors)
        stats["runs"] += 1
        while True:
            try:
                if link.query(timeout=10)["state"] == "Idle":
                    break
            except TimeoutError:
                pass  # the watch thread reports the stall
            time.sleep(0.1)
