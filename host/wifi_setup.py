#!/usr/bin/env python3
"""Gives the ESP32 your WiFi network over USB, from ~/.config/motion/wifi (two lines,
`ssid=...` and `password=...`; never in the repo), and waits for it to join. Prints the
addresses to use. The password is never printed.

  python3 host/wifi_setup.py [--port /dev/ttyUSB0] [--file ~/.config/motion/wifi]

The board keeps them in NVS, joins on every start, and rejoins after dropouts."""
import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import motion_link as ml

CONFIG = Path.home() / ".config" / "motion" / "wifi"


def read_credentials(path):
    values = {}
    for line in path.read_text().splitlines():
        key, sep, value = line.partition("=")
        if sep:
            values[key.strip()] = value.rstrip("\r\n")
    if not values.get("ssid"):
        sys.exit(f"{path}: no ssid= line")
    return values["ssid"], values.get("password", "")


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--port")
    parser.add_argument("--file", type=Path, default=CONFIG)
    args = parser.parse_args()
    ssid, password = read_credentials(args.file.expanduser())
    link = ml.MotionLink(args.port or ml.find_port())
    try:
        for cmd, label in ((f"wifi ssid {ssid}", "wifi ssid"), (f"wifi password {password}", "wifi password")):
            res = link.command(cmd)
            if res.get("type") != "ok":
                sys.exit(f"{label} failed: {res.get('message', res)}")
        print(f"Sent network {ssid!r}; waiting for the board to join...")
        end = time.monotonic() + 30
        info = {}
        while time.monotonic() < end:
            info = link.wifi()
            if info.get("joined"):
                print(f"Joined {info['ssid']} ({info['rssi']} dBm, ch {info['channel']}): "
                      f"ws://{info['ip']}/ws  or  ws://{info['host']}/ws")
                return 0
            time.sleep(1)
        print(f"Not joined after 30 s: {info}")
        return 1
    finally:
        link.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
