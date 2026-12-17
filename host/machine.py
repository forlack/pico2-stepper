"""Klipper-style machine config: which driver each axis uses, on which pins, and the limits.

A config file has a [printer] section, a [stepper_x] section, and a [stepper_y] section for
two motors. Distances are mm, as in Klipper. A wall plotter adds kinematics: wallplotter and a
[wallplotter] section (anchors as FluidNC's); a pen servo adds [pen] (options as Klipper's
[servo]). See the examples in config/ and boards/pico/README.md. The dashboard reads the file and sends it to the
Pico as one `axes` command, as Klipper's host sends its config to the board.
"""
import configparser
import re
from dataclasses import dataclass, field
from pathlib import Path

CONFIG_DIR = Path(__file__).resolve().parent.parent / "config"
# Each board's pins. The config doesn't name its board: the dashboard checks it against
# the board it's connected to, which reports its name in params. The Pico 2 uses GPIO
# 23-25 and 29 itself, and PIO needs a ULN2003's pins in a row. On the ESP32, GPIO 6-11
# are the flash, 34-39 are inputs only, 1 and 3 are the USB serial, and 0, 2, 12 and 15
# set the boot mode, so they're left out. Must match each firmware's own rules.
BOARDS = {
    "pico2": dict(pins=frozenset(range(23)) | {26, 27, 28}, coils_in_a_row=True,
                  pin_text="gpio0-gpio22 or gpio26-gpio28"),
    "esp32": dict(pins=frozenset({4, 5, 13, 14, 16, 17, 18, 19, 21, 22, 23, 25, 26, 27, 32, 33}),
                  coils_in_a_row=False,
                  pin_text="gpio4, 5, 13, 14, 16-19, 21-23, 25-27, 32 or 33"),
}
USABLE_PINS = BOARDS["pico2"]["pins"]
MICROSTEPS = (1, 2, 4, 8, 16, 32)
DEFAULT_FULL_STEPS = {"a4988": 200, "uln2003": 2048}  # 28BYJ-48: 32 steps x 64:1
MOTION = {"rotation_distance", "max_velocity", "max_accel"}
OPTIONS = {
    "a4988": {"driver", "step_pin", "dir_pin", "enable_pin", "microsteps",
              "full_steps_per_rotation"} | MOTION,
    "uln2003": {"driver", "pins", "stepping", "full_steps_per_rotation"} | MOTION,
}
PRINTER = {"kinematics", "max_velocity", "max_accel", "square_corner_velocity"}
KINEMATICS = ("cartesian", "wallplotter")  # built into the firmware (core/motion)
WALL = {"left_anchor", "right_anchor", "segment_length"}
PEN = {"pin", "up_angle", "down_angle", "maximum_servo_angle", "minimum_pulse_width",
       "maximum_pulse_width", "move_time"}
MAX_WORDS = 246  # the board's limit for the words (saved_config::kMaxAxes)


class ConfigError(ValueError):
    pass


@dataclass(frozen=True)
class Pin:
    number: int
    inverted: bool = False  # written with a leading !

    def __str__(self):
        return f"{'!' if self.inverted else ''}GP{self.number}"


def parse_pin(text, where, board="pico2"):
    match = re.fullmatch(r"(!?)\s*(?:gpio|gp)(\d+)", text.strip(), re.IGNORECASE)
    if not match:
        raise ConfigError(f"{where}: '{text}' isn't a pin. Write it as gpio6, or !gpio6 to invert it.")
    number = int(match.group(2))
    if number not in BOARDS[board]["pins"]:
        raise ConfigError(f"{where}: gpio{number} can't be used on the {board}. Use "
                          f"{BOARDS[board]['pin_text']}.")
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
    rotation_distance: float = 30.0  # mm moved per full turn of the shaft
    max_velocity: float = None   # mm/s for this axis; None: the printer's
    max_accel: float = None      # mm/s² for this axis; None: the printer's

    @property
    def steps_per_mm(self):
        return self.steps_per_turn / self.rotation_distance

    @property
    def steps_per_turn(self):
        return self.full_steps * self.microsteps

    @property
    def coils_in_a_row(self):
        """1 if IN1-IN4 are pins in a row going up, -1 going down, 0 if not in a row."""
        for step in (1, -1):
            if self.coils == [self.coils[0] + step * k for k in range(4)]:
                return step
        return 0

    @property
    def reversed(self):
        if self.driver == "uln2003":
            return self.coils_in_a_row == -1
        return self.dir.inverted

    def coil_text(self):
        if self.coils_in_a_row:
            return f"GP{self.coils[0]}-{self.coils[-1]}"
        return "GP" + ", ".join(map(str, self.coils))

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
            first = min(self.coils) if self.coils_in_a_row else ",".join(map(str, self.coils))
            text = f"uln2003 {first} {'half' if self.microsteps == 2 else 'full'}"
        else:
            enable = "-" if not self.enable else f"{'!' if self.enable.inverted else ''}{self.enable.number}"
            text = f"a4988 {self.step.number} {self.dir.number} {enable}"
        motion = f" steps {self.steps_per_turn:.10g} mm {self.rotation_distance:.10g}"
        motion += f" vel {self.max_velocity:.10g}" if self.max_velocity else ""
        motion += f" acc {self.max_accel:.10g}" if self.max_accel else ""
        return f"{self.axis} {text}{' rev' if self.reversed else ''}{motion}"

    def summary(self):
        """One short line, for the dashboard."""
        if self.driver == "uln2003":
            pins = f"ULN2003: IN1-IN4 on {self.coil_text()}"
        else:
            enable = f", EN {'!' if self.enable.inverted else ''}{self.enable.number}" if self.enable else ""
            pins = f"A4988: STEP {self.step.number}, DIR {self.dir.number}{enable}"
        stepping = {"half step": "half", "full step": "full"}.get(self.stepping, f"1/{self.microsteps}")
        return f"{pins} · {stepping} · {self.steps_per_turn:,}/turn{' · reversed' if self.reversed else ''}"

    def describe(self):
        if self.driver == "uln2003":
            pins = f"IN1-IN4 on {self.coil_text()}"
        else:
            pins = f"STEP GP{self.step.number}, DIR {self.dir}" + (f", EN {self.enable}" if self.enable else "")
        name = "ULN2003" if self.driver == "uln2003" else "A4988"
        return f"{name}, {pins}, {self.stepping}, {self.steps_per_turn:,} per turn"


@dataclass
class Wall:
    """[wallplotter]: where each cord leaves its spool, mm from home (the pen's place when the
    board starts or is zeroed). Lines are cut into pieces of segment_length mm."""
    left: tuple
    right: tuple
    segment: float = 2.0

    def words(self):
        return "wall " + " ".join(f"{v:.10g}" for v in (*self.left, *self.right, self.segment))


@dataclass
class Pen:
    """[pen]: a hobby servo that lifts the pen. Angles become pulse widths here."""
    pin: Pin
    up_us: float
    down_us: float
    move_time: float  # seconds the servo takes to move

    def words(self):
        return f"pen {self.pin.number} {self.up_us:.10g} {self.down_us:.10g} {self.move_time * 1000:.10g}"


@dataclass
class Machine:
    name: str
    x: Stepper
    y: Stepper = None
    kinematics: str = "cartesian"
    max_velocity: float = 300.0          # mm/s along the path
    max_accel: float = 3000.0            # mm/s² along the path
    square_corner_velocity: float = 5.0  # mm/s through a 90 degree corner, Klipper's default
    wall: Wall = None
    pen: Pen = None

    def axis_velocity(self, stepper):
        """mm/s: the axis's own limit, never over the printer's."""
        return min(stepper.max_velocity or self.max_velocity, self.max_velocity)

    @property
    def accel(self):
        """One acceleration along the path (mm/s²), so no axis goes over its own."""
        return min([self.max_accel] + [s.max_accel for s in (self.x, self.y) if s and s.max_accel])

    @property
    def xy(self):
        return self.y is not None

    def words(self):
        """As the board reports it in params' "machine": wiring, then what G-code on the
        board needs. Numbers as %.10g, as the firmware writes them."""
        limits = (f" max {self.max_velocity:.10g} {self.max_accel:.10g} "
                  f"{self.square_corner_velocity:.10g}")
        extra = "".join(f" {part.words()}" for part in (self.wall, self.pen) if part)
        return " ".join(s.words() for s in (self.x, self.y) if s) + limits + extra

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


def _float(section, option, where, low, high, default=None):
    if option not in section:
        if default is None:
            raise ConfigError(f"{where}: {option} is missing.")
        return default
    text = section[option]
    try:
        value = float(text)
    except ValueError:
        raise ConfigError(f"{where}: {option} must be a number, not '{text}'.") from None
    if not low <= value <= high:
        raise ConfigError(f"{where}: {option} must be between {low:g} and {high:,g}.")
    return value


def _motion(section, where):
    """rotation_distance (required), and the axis's own max_velocity and max_accel."""
    return dict(rotation_distance=_float(section, "rotation_distance", where, 0.01, 10000),
                max_velocity=_float(section, "max_velocity", where, 0.001, 100000, 0) or None,
                max_accel=_float(section, "max_accel", where, 0.001, 10000000, 0) or None)


def _stepper(axis, section, where, board):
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
        coils = [parse_pin(p, f"{where}: pins", board) for p in need("pins").split(",")]
        numbers = [p.number for p in coils]
        if len(coils) != 4 or any(p.inverted for p in coils):
            raise ConfigError(f"{where}: pins must be the four pins for IN1, IN2, IN3 and IN4.")
        step = 1 if numbers[1] > numbers[0] else -1
        if BOARDS[board]["coils_in_a_row"] and numbers != [numbers[0] + step * k for k in range(4)]:
            raise ConfigError(f"{where}: pins must be four pins in a row, like gpio6, gpio7, gpio8, "
                              "gpio9 (or the other way round, to reverse the motor).")
        stepping = section.get("stepping", "half").strip().lower()
        if stepping not in ("half", "full"):
            raise ConfigError(f"{where}: stepping must be half or full.")
        return Stepper(axis, driver, full_steps, 2 if stepping == "half" else 1, coils=numbers,
                       **_motion(section, where))

    step = parse_pin(need("step_pin"), f"{where}: step_pin", board)
    if step.inverted:
        raise ConfigError(f"{where}: step_pin can't be inverted.")
    direction = parse_pin(need("dir_pin"), f"{where}: dir_pin", board)
    enable = section.get("enable_pin", "").strip()
    enable = parse_pin(enable, f"{where}: enable_pin", board) if enable else None
    need("microsteps")  # must match the switches, so there is no default
    microsteps = _number(section, "microsteps", where, MICROSTEPS)
    return Stepper(axis, driver, full_steps, microsteps, step=step, dir=direction, enable=enable,
                   **_motion(section, where))


def _point(section, option, where):
    text = section.get(option, "").strip()
    if not text:
        raise ConfigError(f"{where}: {option} is missing.")
    try:
        x, y = (float(v) for v in text.split(","))
    except ValueError:
        raise ConfigError(f"{where}: {option} must be two numbers, x, y (mm), not '{text}'.") from None
    return x, y


def _wall(section, where):
    unknown = sorted(set(section) - WALL)
    if unknown:
        raise ConfigError(f"{where}: unknown option '{unknown[0]}'.")
    left, right = _point(section, "left_anchor", where), _point(section, "right_anchor", where)
    if not (left[0] < 0 < right[0] and left[1] > 0 and right[1] > 0):
        raise ConfigError(f"{where}: home (0, 0) must be below both anchors and between them: the left "
                          "anchor at a negative x, the right at a positive x, both at a positive y.")
    return Wall(left, right, _float(section, "segment_length", where, 0.1, 1000, 2.0))


def _pen(section, where, board):
    unknown = sorted(set(section) - PEN)
    if unknown:
        raise ConfigError(f"{where}: unknown option '{unknown[0]}'.")
    if not section.get("pin", "").strip():
        raise ConfigError(f"{where}: pin is missing.")
    pin = parse_pin(section["pin"], f"{where}: pin", board)
    if pin.inverted:
        raise ConfigError(f"{where}: pin can't be inverted.")
    most = _float(section, "maximum_servo_angle", where, 1, 360, 180.0)
    low = _float(section, "minimum_pulse_width", where, 0.0004, 0.0026, 0.001)
    high = _float(section, "maximum_pulse_width", where, 0.0004, 0.0026, 0.002)
    if not low < high:
        raise ConfigError(f"{where}: minimum_pulse_width must be less than maximum_pulse_width.")

    def pulse(option):
        angle = _float(section, option, where, 0, most)
        return (low + (high - low) * angle / most) * 1e6

    return Pen(pin, pulse("up_angle"), pulse("down_angle"), _float(section, "move_time", where, 0, 10, 0.3))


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
    if machine.pen and machine.pen.pin.number in seen:
        raise ConfigError(f"gpio{machine.pen.pin.number} is used twice: the pen's pin must be its own.")


def parse(text, name="config", board="pico2"):
    """board: whose pins to allow (BOARDS)."""
    if board not in BOARDS:
        raise ConfigError(f"{name}: this dashboard doesn't know the board '{board}'.")
    parser = configparser.ConfigParser(delimiters=(":", "="), inline_comment_prefixes=("#", ";"),
                                       interpolation=None, default_section="\0")
    try:
        parser.read_string(text, source=name)
    except configparser.Error as error:
        raise ConfigError(f"{name}: {error.message if hasattr(error, 'message') else error}") from None
    unknown = [s for s in parser.sections() if s not in ("printer", "stepper_x", "stepper_y", "wallplotter", "pen")]
    if unknown:
        raise ConfigError(f"{name}: unknown section [{unknown[0]}]. Use [printer], [stepper_x], "
                          "[stepper_y], [wallplotter] and [pen].")
    for section in ("printer", "stepper_x"):
        if section not in parser:
            raise ConfigError(f"{name}: [{section}] is missing.")
    printer, where = parser["printer"], f"{name} [printer]"
    extra = sorted(set(printer) - PRINTER)
    if extra:
        raise ConfigError(f"{where}: unknown option '{extra[0]}'.")
    kinematics = printer.get("kinematics", "cartesian").strip().lower()
    if kinematics not in KINEMATICS:
        raise ConfigError(f"{where}: kinematics '{kinematics}' isn't built in. Choose "
                          f"{', '.join(KINEMATICS)}.")
    steppers = {axis: _stepper(axis, parser[f"stepper_{axis}"], f"{name} [stepper_{axis}]", board)
                for axis in ("x", "y") if f"stepper_{axis}" in parser}
    wall = None
    if kinematics == "wallplotter":
        if "stepper_y" not in parser:
            raise ConfigError(f"{where}: a wall plotter needs [stepper_y]: [stepper_x] winds the left "
                              "cord and [stepper_y] the right.")
        if "wallplotter" not in parser:
            raise ConfigError(f"{name}: kinematics: wallplotter needs a [wallplotter] section.")
        wall = _wall(parser["wallplotter"], f"{name} [wallplotter]")
    elif "wallplotter" in parser:
        raise ConfigError(f"{name}: [wallplotter] needs kinematics: wallplotter in [printer].")
    pen = _pen(parser["pen"], f"{name} [pen]", board) if "pen" in parser else None
    machine = Machine(name, steppers["x"], steppers.get("y"), kinematics,
                      _float(printer, "max_velocity", where, 0.001, 100000),
                      _float(printer, "max_accel", where, 0.001, 10000000),
                      _float(printer, "square_corner_velocity", where, 0, 100000, 5.0), wall, pen)
    try:
        _check_pins(machine)
    except ConfigError as error:
        raise ConfigError(f"{name}: {error}") from None
    if len(machine.words()) > MAX_WORDS:
        raise ConfigError(f"{name}: too much for the board ({len(machine.words())} characters as words, "
                          f"the most is {MAX_WORDS}). Use fewer decimal places.")
    return machine


def load(path, board="pico2"):
    path = Path(path)
    try:
        text = path.read_text()
    except OSError as error:
        raise ConfigError(f"Can't open {path}: {error.strerror or error}") from None
    return parse(text, path.name, board)


def examples():
    """The config files in config/ and machines/*/, sorted by name."""
    machines = CONFIG_DIR.parent / "machines"
    return sorted([*CONFIG_DIR.glob("*.cfg"), *machines.glob("*/*.cfg")], key=lambda p: p.name)
