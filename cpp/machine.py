"""Klipper-style machine config: which driver each axis uses, and on which pins.

A config file has a [stepper_x] section, and a [stepper_y] section for two motors. See the
examples in config/ and cpp/README.md. The dashboard reads the file and sends it to the
Pico as one `axes` command, as Klipper's host sends its config to the board.
"""
import configparser
import re
from dataclasses import dataclass, field
from pathlib import Path

CONFIG_DIR = Path(__file__).resolve().parent / "config"
# The Pico 2 uses GPIO 23-25 and 29 itself (power, VBUS, LED, VSYS).
USABLE_PINS = frozenset(range(23)) | {26, 27, 28}
MICROSTEPS = (1, 2, 4, 8, 16, 32)
DEFAULT_FULL_STEPS = {"a4988": 200, "uln2003": 2048}  # 28BYJ-48: 32 steps x 64:1
OPTIONS = {
    "a4988": {"driver", "step_pin", "dir_pin", "enable_pin", "microsteps",
              "full_steps_per_rotation"},
    "uln2003": {"driver", "pins", "stepping", "full_steps_per_rotation"},
}


class ConfigError(ValueError):
    pass


@dataclass(frozen=True)
class Pin:
    number: int
    inverted: bool = False  # written with a leading !

    def __str__(self):
        return f"{'!' if self.inverted else ''}GP{self.number}"


def parse_pin(text, where):
    match = re.fullmatch(r"(!?)\s*(?:gpio|gp)(\d+)", text.strip(), re.IGNORECASE)
    if not match:
        raise ConfigError(f"{where}: '{text}' isn't a pin. Write it as gpio6, or !gpio6 to invert it.")
    number = int(match.group(2))
    if number not in USABLE_PINS:
        raise ConfigError(f"{where}: gpio{number} can't be used. Use gpio0-gpio22 or gpio26-gpio28.")
    return Pin(number, match.group(1) == "!")


@dataclass
class Stepper:
    axis: str              # "x" or "y"
    driver: str            # "a4988" or "uln2003"
    full_steps: int        # per turn of the shaft
    microsteps: int        # A4988: its switches. ULN2003: 2 for half step, 1 for full
    step: Pin = None       # A4988
    dir: Pin = None
    enable: Pin = None     # optional
    coils: list = field(default_factory=list)  # ULN2003: the pins for IN1-IN4, in order

    @property
    def steps_per_turn(self):
        return self.full_steps * self.microsteps

    @property
    def reversed(self):
        if self.driver == "uln2003":
            return self.coils[0] > self.coils[-1]
        return self.dir.inverted

    @property
    def stepping(self):
        if self.driver == "uln2003":
            return "half step" if self.microsteps == 2 else "full step"
        return "full step" if self.microsteps == 1 else f"1/{self.microsteps} microstepping"

    def pins(self):
        if self.driver == "uln2003":
            return list(self.coils)
        return [p.number for p in (self.step, self.dir, self.enable) if p]

    def words(self):
        """This axis as the Pico's `axes` command takes it."""
        if self.driver == "uln2003":
            text = f"uln2003 {min(self.coils)} {'half' if self.microsteps == 2 else 'full'}"
        else:
            enable = "-" if not self.enable else f"{'!' if self.enable.inverted else ''}{self.enable.number}"
            text = f"a4988 {self.step.number} {self.dir.number} {enable}"
        return f"{self.axis} {text}{' rev' if self.reversed else ''}"

    def summary(self):
        """One short line, for the dashboard."""
        if self.driver == "uln2003":
            pins = f"ULN2003: IN1-IN4 on GP{self.coils[0]}-{self.coils[-1]}"
        else:
            enable = f", EN {'!' if self.enable.inverted else ''}{self.enable.number}" if self.enable else ""
            pins = f"A4988: STEP {self.step.number}, DIR {self.dir.number}{enable}"
        stepping = {"half step": "half", "full step": "full"}.get(self.stepping, f"1/{self.microsteps}")
        return f"{pins} · {stepping} · {self.steps_per_turn:,}/turn{' · reversed' if self.reversed else ''}"

    def describe(self):
        if self.driver == "uln2003":
            first, last = self.coils[0], self.coils[-1]
            pins = f"IN1-IN4 on GP{first}-GP{last}"
        else:
            pins = f"STEP GP{self.step.number}, DIR {self.dir}" + (f", EN {self.enable}" if self.enable else "")
        name = "ULN2003" if self.driver == "uln2003" else "A4988"
        return f"{name}, {pins}, {self.stepping}, {self.steps_per_turn:,} per turn"


@dataclass
class Machine:
    name: str
    x: Stepper
    y: Stepper = None

    @property
    def xy(self):
        return self.y is not None

    def words(self):
        """As the Pico reports it in params' "machine"."""
        return " ".join(s.words() for s in (self.x, self.y) if s)

    def command(self):
        return f"axes {self.words()}"


def _number(section, option, where, choices=None):
    text = section[option]
    try:
        value = int(text)
    except ValueError:
        raise ConfigError(f"{where}: {option} must be a whole number, not '{text}'.") from None
    if choices and value not in choices:
        raise ConfigError(f"{where}: {option} must be one of {', '.join(map(str, choices))}.")
    if value < 1:
        raise ConfigError(f"{where}: {option} must be at least 1.")
    return value


def _stepper(axis, section, where):
    driver = section.get("driver", "").strip().lower()
    if driver not in OPTIONS:
        raise ConfigError(f"{where}: driver must be a4988 or uln2003.")
    unknown = sorted(set(section) - OPTIONS[driver])
    if unknown:
        raise ConfigError(f"{where}: unknown option '{unknown[0]}' for driver {driver}.")
    full_steps = (_number(section, "full_steps_per_rotation", where)
                  if "full_steps_per_rotation" in section else DEFAULT_FULL_STEPS[driver])

    def need(option):
        if option not in section or not section[option].strip():
            raise ConfigError(f"{where}: {option} is missing.")
        return section[option]

    if driver == "uln2003":
        coils = [parse_pin(p, f"{where}: pins") for p in need("pins").split(",")]
        numbers = [p.number for p in coils]
        if len(coils) != 4 or any(p.inverted for p in coils):
            raise ConfigError(f"{where}: pins must be the four pins for IN1, IN2, IN3 and IN4.")
        step = 1 if numbers[1] > numbers[0] else -1
        if numbers != [numbers[0] + step * k for k in range(4)]:
            raise ConfigError(f"{where}: pins must be four pins in a row, like gpio6, gpio7, gpio8, "
                              "gpio9 (or the other way round, to reverse the motor).")
        stepping = section.get("stepping", "half").strip().lower()
        if stepping not in ("half", "full"):
            raise ConfigError(f"{where}: stepping must be half or full.")
        return Stepper(axis, driver, full_steps, 2 if stepping == "half" else 1, coils=numbers)

    step = parse_pin(need("step_pin"), f"{where}: step_pin")
    if step.inverted:
        raise ConfigError(f"{where}: step_pin can't be inverted.")
    direction = parse_pin(need("dir_pin"), f"{where}: dir_pin")
    enable = section.get("enable_pin", "").strip()
    enable = parse_pin(enable, f"{where}: enable_pin") if enable else None
    need("microsteps")  # must match the switches, so there is no default
    microsteps = _number(section, "microsteps", where, MICROSTEPS)
    return Stepper(axis, driver, full_steps, microsteps, step=step, dir=direction, enable=enable)


def _check_pins(machine):
    seen = {}  # pin -> (stepper, is an enable pin)
    for stepper in (machine.x, machine.y):
        if not stepper:
            continue
        for number in stepper.pins():
            is_enable = bool(stepper.enable) and number == stepper.enable.number
            if number in seen:
                other, other_enable = seen[number]
                shared = (is_enable and other_enable and other is not stepper
                          and other.enable.inverted == stepper.enable.inverted)
                if not shared:
                    raise ConfigError(f"gpio{number} is used twice. Only an enable_pin can be shared, "
                                      "by two A4988s, written the same way.")
            seen[number] = (stepper, is_enable)


def parse(text, name="config"):
    parser = configparser.ConfigParser(delimiters=(":", "="), inline_comment_prefixes=("#", ";"),
                                       interpolation=None, default_section="\0")
    try:
        parser.read_string(text, source=name)
    except configparser.Error as error:
        raise ConfigError(f"{name}: {error.message if hasattr(error, 'message') else error}") from None
    unknown = [s for s in parser.sections() if s not in ("stepper_x", "stepper_y")]
    if unknown:
        raise ConfigError(f"{name}: unknown section [{unknown[0]}]. Use [stepper_x] and [stepper_y].")
    if "stepper_x" not in parser:
        raise ConfigError(f"{name}: [stepper_x] is missing.")
    steppers = {axis: _stepper(axis, parser[f"stepper_{axis}"], f"{name} [stepper_{axis}]")
                for axis in ("x", "y") if f"stepper_{axis}" in parser}
    machine = Machine(name, steppers["x"], steppers.get("y"))
    try:
        _check_pins(machine)
    except ConfigError as error:
        raise ConfigError(f"{name}: {error}") from None
    return machine


def load(path):
    path = Path(path)
    try:
        text = path.read_text()
    except OSError as error:
        raise ConfigError(f"Can't open {path}: {error.strerror or error}") from None
    return parse(text, path.name)


def examples():
    """The config files in config/, sorted by name."""
    return sorted(CONFIG_DIR.glob("*.cfg"))
