#!/usr/bin/env python3
"""Tests machine config files (machine.py). The Pico's own checks are in machine_test.cpp."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import machine

A4988 = """
[stepper_x]
driver: a4988
step_pin: gpio3
dir_pin: gpio4
enable_pin: !gpio2
microsteps: 4
"""
ULN = """
[stepper_{axis}]
driver: uln2003
pins: {pins}
"""


def rejects(text, part):
    try:
        machine.parse(text, "test.cfg")
    except machine.ConfigError as error:
        assert part in str(error), (part, str(error))
        return
    raise AssertionError(f"accepted, but wanted '{part}':\n{text}")


def main():
    # Every example loads, and says what the Pico's `axes` command expects.
    words = {p.name: machine.load(p).words() for p in machine.examples()}
    assert words == {
        "a4988.cfg": "x a4988 3 4 !2",
        "byj-bipolar-a4988.cfg": "x a4988 3 4 !2",
        "byj-uln2003.cfg": "x uln2003 6 half",
        "xy-byj.cfg": "x uln2003 6 half y a4988 3 4 !2",
        "xy-two-uln2003.cfg": "x uln2003 6 half y uln2003 10 half",
    }, words
    m = machine.load(machine.CONFIG_DIR / "xy-byj.cfg")
    assert m.xy and m.x.steps_per_turn == 4096 and m.y.steps_per_turn == 2048 * 8
    assert machine.parse(A4988).x.steps_per_turn == 800  # 200 full steps by default

    # Reversing: pins listed the other way, or an inverted DIR. GP and gpio both work.
    m = machine.parse(ULN.format(axis="x", pins="GP9, GP8, gp7, gpio6")
                      + A4988.replace("stepper_x", "stepper_y").replace("gpio4", "!gpio4"))
    assert m.command() == "axes x uln2003 6 half rev y a4988 3 4 !2 rev", m.command()
    assert m.x.summary() == "ULN2003: IN1-IN4 on GP9-6 · half · 4,096/turn · reversed"
    # Two A4988s may share EN, written the same way. Without EN, or active high.
    two = A4988 + A4988.replace("stepper_x", "stepper_y").replace("gpio3", "gpio5").replace("gpio4", "gpio6")
    assert machine.parse(two).words() == "x a4988 3 4 !2 y a4988 5 6 !2"
    assert machine.parse(A4988.replace("enable_pin: !gpio2", "")).words() == "x a4988 3 4 -"
    assert machine.parse(A4988.replace("!gpio2", "gpio2")).words() == "x a4988 3 4 2"
    assert machine.parse(A4988.replace("microsteps: 4", "microsteps: 4  # switches")).x.microsteps == 4

    rejects("", "[stepper_x] is missing")
    rejects(A4988 + "[stepper_z]\n", "unknown section [stepper_z]")
    rejects(A4988.replace("a4988", "tmc2209"), "driver must be a4988 or uln2003")
    rejects(A4988 + "rotation_distance: 40\n", "unknown option 'rotation_distance'")
    rejects(A4988.replace("microsteps: 4", ""), "microsteps is missing")
    rejects(A4988.replace("microsteps: 4", "microsteps: 3"), "microsteps must be one of")
    rejects(A4988.replace("microsteps: 4", "microsteps: four"), "whole number")
    rejects(A4988.replace("step_pin: gpio3", ""), "step_pin is missing")
    rejects(A4988.replace("step_pin: gpio3", "step_pin: !gpio3"), "can't be inverted")
    rejects(A4988.replace("gpio3", "pin3"), "isn't a pin")
    rejects(A4988.replace("gpio3", "gpio25"), "gpio25 can't be used")
    rejects(A4988.replace("gpio3", "gpio4"), "gpio4 is used twice")
    rejects(two.replace("!gpio2", "gpio2", 1), "gpio2 is used twice")  # EN written two ways
    rejects(ULN.format(axis="x", pins="gpio6, gpio7, gpio8"), "four pins for IN1")
    rejects(ULN.format(axis="x", pins="gpio6, gpio7, gpio9, gpio8"), "four pins in a row")
    rejects(ULN.format(axis="x", pins="gpio6, gpio7, gpio8, !gpio9"), "four pins for IN1")
    rejects(ULN.format(axis="x", pins="gpio20, gpio21, gpio22, gpio23"), "gpio23 can't be used")
    rejects(ULN.format(axis="x", pins="gpio6, gpio7, gpio8, gpio9") + "stepping: quarter\n",
            "stepping must be half or full")
    rejects(ULN.format(axis="x", pins="gpio2, gpio3, gpio4, gpio5")
            + A4988.replace("stepper_x", "stepper_y"), "is used twice")
    rejects(ULN.format(axis="y", pins="gpio6, gpio7, gpio8, gpio9"), "[stepper_x] is missing")
    rejects("stepper_x\n", "test.cfg")  # no section header
    try:
        machine.load("/no/such.cfg")
        raise AssertionError("loaded a missing file")
    except machine.ConfigError as error:
        assert "Can't open /no/such.cfg" in str(error)
    print("config tests passed")


if __name__ == "__main__":
    main()
