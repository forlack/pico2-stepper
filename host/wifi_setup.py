#!/usr/bin/env python3
"""Gives the ESP32 your WiFi network over USB, from ~/.config/motion/wifi (two lines,
`ssid=...` and `password=...`; never in the repo), and waits for it to join. Prints the
addresses to use. The password is never printed.

  python3 host/wifi_setup.py [--port /dev/ttyUSB0] [--file ~/.config/motion/wifi]

The board keeps them (NVS), joins on every start, and joins again after a dropout. `$I`
shows the WiFi state."""
import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from grbl_send import GrblLink, find_port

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
    link = GrblLink(args.port or find_port())
    for setting, value in (("$Sta/SSID", ssid), ("$Sta/Password", password)):
        # Only the setting's name and the reply code are ever shown: an old firmware would
        # echo the whole line ("... isn't supported"), password included.
        try:
            reply, _ = link.command(f"{setting}={value}")
        except TimeoutError:
            sys.exit(f"{setting}: no reply from the board")
        if reply != "ok":
            sys.exit(f"{setting}: {reply} (is this firmware older than WiFi support?)")
    print(f"Sent the network {ssid!r}; waiting for the board to join...")
    end = time.monotonic() + 30
    while time.monotonic() < end:
        _, before = link.command("$I")
        wifi = [line for line in before if line.startswith("[MSG:WiFi")]
        if wifi and "joined" in wifi[0]:
            print(wifi[0][5:-1])
            link.close()
            return 0
        time.sleep(1)
    print(f"Not joined after 30 s: {wifi[0][5:-1] if wifi else 'no WiFi report'}")
    link.close()
    return 1


if __name__ == "__main__":
    sys.exit(main())
