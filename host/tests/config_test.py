#!/usr/bin/env python3
"""Tests machine config files (machine.py). The Pico's own checks are in machine_test.cpp."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import machine

PRINTER = """
[printer]
max_velocity: 300
max_accel: 3000
"""
A4988 = PRINTER + """
[stepper_x]
driver: a4988
step_pin: gpio3
dir_pin: gpio4
enable_pin: !gpio2
microsteps: 4
rotation_distance: 40
"""
ULN = """
[stepper_{axis}]
driver: uln2003
pins: {pins}
rotation_distance: 30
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
    # Examples named esp32-... are for the ESP32's pins.
    words = {p.name: machine.load(p, "esp32" if p.name.startswith("esp32-") else "pico2").words()
             for p in machine.examples()}
    assert words == {
        "a4988.cfg": "x a4988 3 4 !2 steps 800 mm 30 max 450 600 5",
        "byj-bipolar-a4988.cfg": "x a4988 3 4 !2 steps 16384 mm 30 max 10 20 5",
        "byj-uln2003.cfg": "x uln2003 6 half steps 4096 mm 30 max 10 20 5",
        "esp32-byj-uln2003.cfg": "x uln2003 25,26,27,14 half steps 4096 mm 30 max 10 20 5",
        "xy-byj.cfg": "x uln2003 6 half steps 4096 mm 30 y a4988 3 4 !2 steps 16384 mm 30 max 10 20 5",
        "xy-two-uln2003.cfg": "x uln2003 6 half steps 4096 mm 30 y uln2003 10 half steps 4096 mm 30 max 10 20 5",
        "esp32-wall-plotter.cfg": ("x uln2003 25,26,27,14 half steps 4096 mm 62.83 y uln2003 16 half steps 4096 "
                                   "mm 62.83 max 15 30 5 wall -300 400 300 400 5 pen 13 1250 1500 300"),
    }, words

    # A wall plotter and a pen: anchors, angles to pulse widths, and what's refused.
    wall = (machine.examples()[[p.name for p in machine.examples()].index("esp32-wall-plotter.cfg")]).read_text()
    m = machine.parse(wall, board="esp32")
    assert m.wall.left == (-300, 400) and m.wall.segment == 5 and m.pen.up_us == 1250 and m.pen.move_time == 0.3
    for change, part in (
            (("kinematics: wallplotter", "kinematics: cartesian"), "needs kinematics: wallplotter"),
            (("[wallplotter]", "[other]"), "unknown section [other]"),
            (("left_anchor: -300, 400", "left_anchor: 10, 400"), "must be below both anchors"),
            (("right_anchor: 300, 400", "right_anchor: 300"), "must be two numbers"),
            (("segment_length: 5 ", "segment_length: 0 "), "segment_length must be between"),
            (("pin: gpio13", "pin: gpio16"), "gpio16 is used twice"),
            (("pin: gpio13", "pin: gpio2"), "gpio2 can't be used on the esp32"),
            (("down_angle: 90", "down_angle: 190"), "down_angle must be between 0 and 180"),
            (("minimum_pulse_width: 0.001", "minimum_pulse_width: 0.003"), "minimum_pulse_width must be"),
            (("move_time: 0.3 ", "move_time: 0.3\nspeed: 4 "), "unknown option 'speed'")):
        try:
            machine.parse(wall.replace(*change), board="esp32")
        except machine.ConfigError as error:
            assert part in str(error), (part, str(error))
        else:
            raise AssertionError(f"accepted {change}")
    # Without [stepper_y] there is no right cord.
    start, end = wall.index("[stepper_y]"), wall.index("[pen]")
    try:
        machine.parse(wall[:start] + wall[end:], board="esp32")
    except machine.ConfigError as error:
        assert "a wall plotter needs [stepper_y]" in str(error), str(error)
    else:
        raise AssertionError("a wall plotter without [stepper_y]")
    m = machine.load(machine.CONFIG_DIR / "xy-byj.cfg")
    assert m.xy and m.x.steps_per_turn == 4096 and m.y.steps_per_turn == 2048 * 8
    assert machine.parse(A4988).x.steps_per_turn == 800  # 200 full steps by default

    # Reversing: pins listed the other way, or an inverted DIR. GP and gpio both work.
    m = machine.parse(ULN.format(axis="x", pins="GP9, GP8, gp7, gpio6")
                      + A4988.replace("stepper_x", "stepper_y").replace("gpio4", "!gpio4"))
    assert m.x.steps_per_mm == 4096 / 30 and m.y.steps_per_mm == 800 / 40
    assert m.command() == ("axes x uln2003 6 half rev steps 4096 mm 30 y a4988 3 4 !2 rev steps 800 "
                           "mm 40 max 300 3000 5"), m.command()
    assert m.x.summary() == "ULN2003: IN1-IN4 on GP9-6 · half · 4,096/turn · reversed"
    # Two A4988s may share EN, written the same way. Without EN, or active high.
    two = A4988 + A4988.replace(PRINTER, "").replace("stepper_x", "stepper_y").replace("gpio3", "gpio5").replace("gpio4", "gpio6")
    wiring = lambda text: machine.parse(text).words().replace(" steps 800 mm 40", "").replace(" max 300 3000 5", "")
    assert wiring(two) == "x a4988 3 4 !2 y a4988 5 6 !2"
    assert wiring(A4988.replace("enable_pin: !gpio2", "")) == "x a4988 3 4 -"
    assert wiring(A4988.replace("!gpio2", "gpio2")) == "x a4988 3 4 2"
    assert machine.parse(A4988 + "max_velocity: 50.5\nmax_accel: 1e3\n").words() == \
        "x a4988 3 4 !2 steps 800 mm 40 vel 50.5 acc 1000 max 300 3000 5"
    assert machine.parse(A4988.replace("microsteps: 4", "microsteps: 4  # switches")).x.microsteps == 4

    # Limits in mm, as Klipper: the printer's, and optionally each axis's own.
    m = machine.parse(A4988 + "max_velocity: 50\nmax_accel: 500\n")
    assert m.kinematics == "cartesian" and m.axis_velocity(m.x) == 50 and m.accel == 500
    assert m.square_corner_velocity == 5  # Klipper's default
    m = machine.parse(A4988 + "max_velocity: 900\n")  # never over the printer's
    assert m.axis_velocity(m.x) == 300 and m.accel == 3000
    rejects(A4988.replace("max_accel: 3000", ""), "max_accel is missing")
    rejects(A4988.replace("rotation_distance: 40", ""), "rotation_distance is missing")
    rejects(A4988.replace("rotation_distance: 40", "rotation_distance: 0"), "between 0.01")
    rejects(A4988.replace("max_velocity: 300", "max_velocity: fast"), "must be a number")
    rejects(A4988.replace("[printer]", "[printer]\nkinematics: corexy"), "kinematics 'corexy' isn't built in")
    rejects(A4988.replace("[printer]", "[printer]\nmax_z_velocity: 5"), "unknown option 'max_z_velocity'")
    rejects(A4988.replace(PRINTER, ""), "[printer] is missing")
    # Pins depend on the board. On the ESP32 a ULN2003's pins needn't be in a row.
    esp = PRINTER + ULN.format(axis="x", pins="gpio25, gpio26, gpio27, gpio14")
    m = machine.parse(esp, board="esp32")
    assert m.words() == "x uln2003 25,26,27,14 half steps 4096 mm 30 max 300 3000 5", m.words()
    assert m.x.summary().startswith("ULN2003: IN1-IN4 on GP25, 26, 27, 14 · half") and not m.x.reversed
    assert machine.parse(PRINTER + ULN.format(axis="x", pins="gpio19, gpio18, gpio17, gpio16"),
                         board="esp32").words().startswith("x uln2003 16 half rev")
    rejects(esp.replace("gpio25, gpio26, gpio27, gpio14", "gpio6, gpio7, gpio9, gpio8"), "four pins in a row")  # the Pico's rule
    for text, part in ((A4988, "gpio3 can't be used on the esp32"),
                       (PRINTER + ULN.format(axis="x", pins="gpio6, gpio7, gpio8, gpio9"), "gpio6 can't be used")):
        try:
            machine.parse(text, board="esp32")
            raise AssertionError(part)
        except machine.ConfigError as error:
            assert part in str(error), error
    rejects(PRINTER, "[stepper_x] is missing")
    rejects(A4988 + "[stepper_z]\n", "unknown section [stepper_z]")
    rejects(A4988.replace("a4988", "tmc2209"), "driver must be a4988 or uln2003")
    rejects(A4988 + "position_max: 200\n", "unknown option 'position_max'")
    rejects(A4988.replace("microsteps: 4", ""), "microsteps is missing")
    rejects(A4988.replace("microsteps: 4", "microsteps: 3"), "microsteps must be one of")
    rejects(A4988.replace("microsteps: 4", "microsteps: four"), "whole number")
    rejects(A4988.replace("step_pin: gpio3", ""), "step_pin is missing")
    rejects(A4988.replace("step_pin: gpio3", "step_pin: !gpio3"), "can't be inverted")
    rejects(A4988.replace("gpio3", "pin3"), "isn't a pin")
    rejects(A4988.replace("gpio3", "gpio25"), "gpio25 can't be used")
    rejects(A4988.replace("gpio3", "gpio4"), "gpio4 is used twice")
    rejects(two.replace("!gpio2", "gpio2", 1), "gpio2 is used twice")  # EN written two ways
    rejects(PRINTER + ULN.format(axis="x", pins="gpio6, gpio7, gpio8"), "four pins for IN1")
    rejects(PRINTER + ULN.format(axis="x", pins="gpio6, gpio7, gpio9, gpio8"), "four pins in a row")
    rejects(PRINTER + ULN.format(axis="x", pins="gpio6, gpio7, gpio8, !gpio9"), "four pins for IN1")
    rejects(PRINTER + ULN.format(axis="x", pins="gpio20, gpio21, gpio22, gpio23"), "gpio23 can't be used")
    rejects(PRINTER + ULN.format(axis="x", pins="gpio6, gpio7, gpio8, gpio9") + "stepping: quarter\n",
            "stepping must be half or full")
    rejects(ULN.format(axis="x", pins="gpio2, gpio3, gpio4, gpio5")
            + A4988.replace("stepper_x", "stepper_y"), "is used twice")
    rejects(PRINTER + ULN.format(axis="y", pins="gpio6, gpio7, gpio8, gpio9"), "[stepper_x] is missing")
    rejects("stepper_x\n", "test.cfg")  # no section header
    try:
        machine.load("/no/such.cfg")
        raise AssertionError("loaded a missing file")
    except machine.ConfigError as error:
        assert "Can't open /no/such.cfg" in str(error)
    print("config tests passed")


if __name__ == "__main__":
    main()
