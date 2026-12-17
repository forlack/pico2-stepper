#!/usr/bin/env python3
"""Soak test of the ESP32's WiFi WebSocket link over Motion Protocol v1: polls `status` at
10 Hz for N minutes and prints `wifi` health every minute. Fails on disconnect, timeout, or error.

  python3 host/tests/wifi_soak.py [ws://motion.local/ws] [MINUTES]"""
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import motion_link as ml

port = sys.argv[1] if len(sys.argv) > 1 else "ws://motion.local/ws"
minutes = float(sys.argv[2]) if len(sys.argv) > 2 else 10.0

link = ml.MotionLink(port)
print(f"Soaking {port} for {minutes:g} min ({link.hello})")
print("  wifi:", link.wifi())

start = time.monotonic()
end = start + minutes * 60
next_report = start + 60
polls = errors = 0
worst_gap = 0.0
last_ok = start

try:
    while time.monotonic() < end:
        t0 = time.monotonic()
        st = link.status()
        dt = time.monotonic() - t0
        if st.get("type") != "status":
            errors += 1
            print(f"  ERROR at {time.monotonic() - start:.1f}s: {st}")
        else:
            polls += 1
            worst_gap = max(worst_gap, dt)
            last_ok = time.monotonic()
        if time.monotonic() >= next_report:
            w = link.wifi()
            print(f"  {(time.monotonic() - start) / 60:.1f} min: polls={polls} errors={errors} "
                  f"worst={worst_gap:.2f}s rssi={w.get('rssi')} heap={w.get('heap')} "
                  f"(least {w.get('least_heap')}) misses={w.get('ping_misses')} rejoins={w.get('rejoins')}")
            next_report += 60
        time.sleep(max(0.0, 0.1 - dt))
finally:
    w = {}
    try:
        w = link.wifi()
    except Exception:
        pass
    link.close()

print(f"PASS: {minutes:g} min, polls={polls}, errors={errors}, worst={worst_gap:.2f}s, wifi={w}")
sys.exit(1 if errors else 0)
