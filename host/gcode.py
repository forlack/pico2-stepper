"""Simple G-code for X, or X and Y. Turns text into joined moves for the Pico. No window code.

  G0 / G1 X.. Y.. F..  move (Y only in X/Y mode). F is mm/min and stays set. Before any F, G0 uses the max
                    speed, and G1 is an error
  G90 / G91         absolute (the default) or relative positions
  G92 X.. Y..       call the current position X (and Y). Only lasts for this run. G10 L20 X..
                    does the same
  G4 P.. or S..     pause for P milliseconds or S seconds
  G21               millimetres. This is the default, and the only choice
  M2 / M30          end of the program

With a pen, Z and M3/M4/M5 lift and lower it: Z above 0 is up, Z 0 or below is down (G91 adds
to it, G92 Z renames it); M3 and M4 lower it (M3 S0 lifts it) and M5 lifts it. A change ends
the job, before the line's move. With kinematics (WallPlotter), lines are cut into pieces and
moves are in motor mm. The same maths as core/motion/gcode.cpp, line for line.

Anything else is an error, so nothing is skipped without saying so. With x_only, other
axes, M codes and $ commands are skipped and counted, so files for bigger machines can be tried.

In X/Y mode the planner works along the path in X microsteps: one Y microstep counts as
weight = X microsteps per mm / Y microsteps per mm. Speeds and accel are in those units.
"""
import math
import re
from dataclasses import dataclass, field

import numpy as np

# The motion maths' number, as core/motion's `real`: single precision. Every sum below is
# done in float32, in the C++ order, so both give the same bits (gcode_cross_test.py).
F = np.float32

PICO_MAX_SPEED = 150_000  # microsteps/s
PICO_MAX_ACCEL = 2_000_000
PICO_MAX_STEPS = 16_000_000  # in one joined move
PICO_MAX_XY_STEPS = 8_000_000  # in one X/Y move, for each axis
PICO_MAX_PATH_SPEED = 1_000_000  # X/Y: weighted microsteps/s
OTHER_AXES = "XYZEABCUVW"
MAX_ERRORS = 20

WORD = re.compile(r"([A-Z])\s*([-+]?(?:\d+\.?\d*|\.\d+))\s*")
MOTION = {0: "G0", 1: "G1"}


@dataclass
class Job:
    """Moves joined together, then a pause at rest, or a pen change."""
    # (microsteps, microsteps/s), or in X/Y mode (X microsteps, Y microsteps, path speed)
    moves: list = field(default_factory=list)
    pause: float = 0.0  # seconds
    pen: str = None     # "up" or "down": the pen moves after the moves


@dataclass
class Program:
    jobs: list = field(default_factory=list)
    errors: list = field(default_factory=list)   # (line number, message)
    slowed: list = field(default_factory=list)   # line numbers over the max speed
    skipped: int = 0    # x_only: lines that had something left out
    too_short: int = 0  # moves under a microstep. Their distance is kept for the next one
    end: float = 0.0    # where X finishes, in mm, ignoring G92
    end_y: float = 0.0  # and Y, in X/Y mode
    end_line: int = None  # the line with M2 or M30: lines after it are ignored

    @property
    def moves(self):
        return [move for job in self.jobs for move in job.moves]


def _length(dx, dy):
    # sqrt of the sum of squares, as core/motion/wall_plotter.cpp: the same to the last bit
    dx, dy = F(dx), F(dy)
    return np.sqrt(dx * dx + dy * dy)


class WallPlotter:
    """Wall (string) plotter kinematics, as core/motion/wall_plotter.cpp. left and right:
    (x, y) of each anchor from home, mm. A motor's position is its cord's length minus its
    length at home."""

    def __init__(self, left, right, segment):
        self.left, self.right, self.segment = (F(left[0]), F(left[1])), (F(right[0]), F(right[1])), F(segment)
        zero = F(0)
        self.home = (_length(zero - self.left[0], zero - self.left[1]), _length(zero - self.right[0], zero - self.right[1]))

    def linear(self):
        return False

    def segments(self, a, b):
        pieces = _length(F(b[0]) - F(a[0]), F(b[1]) - F(a[1])) / self.segment
        return math.ceil(pieces - F(1e-4))

    def to_motors(self, xy):
        """Cord lengths from home, or None if the point can't be reached."""
        x, y = F(xy[0]), F(xy[1])
        (lx, ly), (rx, ry) = self.left, self.right
        if not (x > lx and x < rx and y < ly and y < ry):
            return None
        return [_length(x - lx, y - ly) - self.home[0], _length(x - rx, y - ry) - self.home[1]]

    def from_motors(self, motors):
        l1, l2 = F(motors[0]) + self.home[0], F(motors[1]) + self.home[1]
        ux, uy = self.right[0] - self.left[0], self.right[1] - self.left[1]
        d = _length(ux, uy)
        ux = ux / d
        uy = uy / d
        a = (l1 * l1 - l2 * l2 + d * d) / (F(2) * d)
        h = np.sqrt(max(F(0), l1 * l1 - a * a))
        return [self.left[0] + a * ux + h * uy, self.left[1] + a * uy - h * ux]


def strip_comments(line):
    """Returns the line without comments, or None if a bracket isn't closed."""
    line = re.sub(r"\([^()]*\)", " ", line.split(";")[0])
    return None if "(" in line or ")" in line else line


def weight(steps_per_mm, y_steps_per_mm):
    """X microsteps per Y microstep of travel."""
    return steps_per_mm / y_steps_per_mm


def parse(text, steps_per_mm, max_speed, start_steps=0, x_only=False, y=None, path_speed=None,
          kinematics=None, max_segments=None, pen=False, pen_down=False):
    """steps_per_mm: microsteps per mm. max_speed: mm/s. start_steps: where X is now.
    y: (microsteps per mm, max speed in mm/s, where Y is now) for X/Y moves. Each move is
    then slowed so neither axis goes over its own max speed. path_speed: the most along the
    path in mm/s (the config's [printer] max_velocity). kinematics: None for Cartesian, or
    a WallPlotter (X/Y only). max_segments: the most pieces a line is cut into. pen: Z and
    M3/M4/M5 move a pen, which starts down if pen_down."""
    program = Program()
    job = Job()
    axes = "XY" if y else "X"
    per_mm = [F(steps_per_mm)] + ([F(y[0])] if y else [])
    starts = [start_steps] + ([y[2]] if y else [])
    # mm/s for each axis
    tops = [min(F(v) * k, F(PICO_MAX_SPEED)) / k for v, k in zip([max_speed] + ([y[1]] if y else []), per_mm)]
    top = tops[0] * per_mm[0]
    longest = PICO_MAX_XY_STEPS if y else PICO_MAX_STEPS
    others = "".join(letter for letter in OTHER_AXES if letter not in axes and not (pen and letter == "Z"))
    relative = False
    motion = None
    feed = None                        # mm/s
    # Cartesian mm, in double: G91 adds every move to it (float would drift). Only the maths
    # of each piece is float32, as in the C++.
    position = [F(s) / k for s, k in zip(starts, per_mm)]
    if kinematics:
        position = kinematics.from_motors(position)
    position = [float(v) for v in position]
    planned = list(starts)             # whole microsteps sent so far
    offset = [0.0] * len(axes)         # G92: what the program uses = position - offset
    pen_is_down = pen_down
    z = 0.0                            # the pen's Z, as the program calls it

    for number, raw in enumerate(text.splitlines(), 1):
        if len(program.errors) >= MAX_ERRORS:
            break

        def error(message):
            program.errors.append((number, message))

        line = strip_comments(raw)
        if line is None:
            error("a comment bracket isn't closed")
            continue
        line = line.split("*")[0].strip().upper()  # * starts a checksum
        if not line or line == "%":
            continue
        if line.startswith("$"):  # a controller setting, such as GRBL's
            if x_only:
                program.skipped += 1
            else:
                error("$ commands aren't supported")
            continue
        words, at = [], 0
        while at < len(line):
            match = WORD.match(line, at)
            if not match:
                break
            words.append((match[1], float(match[2])))
            at = match.end()
        if at < len(line):
            error(f"can't read '{line[at:at + 20]}'")
            continue
        if words[0][0] == "N":  # line number
            words.pop(0)

        commands = [(k, v) for k, v in words if k in "GM"]
        values = {}
        duplicate = None
        for letter, value in words:
            if letter not in "GM":
                duplicate = letter if letter in values else duplicate
                values[letter] = value
        if duplicate:
            error(f"{duplicate} is used twice")
            continue
        left_out = False

        # Read every command before acting on any, so a bad line does nothing.
        action = None  # "move", "set", "pause", "pen" or "end"
        new_relative, new_motion, problem = relative, motion, None
        lower = False
        for letter, value in commands:
            code = f"{letter}{value:g}"
            chosen = None
            if letter == "G" and value in MOTION:
                new_motion, chosen = int(value), "move"
            elif code in ("G90", "G91"):
                new_relative = code == "G91"
            elif code == "G21":
                pass
            elif code == "G92" or (code == "G10" and values.get("L") == 20):
                chosen = "set"
            elif code == "G4":
                chosen = "pause"
            elif code in ("M2", "M30"):
                chosen = "end"
            elif pen and code in ("M3", "M4", "M5"):
                chosen, lower = "pen", code != "M5"
            elif code == "G28":
                problem = "G28 needs a home switch, and there isn't one"
            elif code in ("G2", "G3"):
                problem = f"{code} (an arc) isn't supported"
            elif code == "G20":
                problem = "G20 (inches) isn't supported, only millimetres"
            elif code in ("M17", "M18", "M84"):
                problem = f"{code}: G-code can't turn the driver on or off. Use the buttons"
                if x_only:
                    problem, left_out = None, True
            elif letter == "M" and x_only:
                left_out = True
            else:
                problem = f"{code} isn't supported"
            if problem:
                break
            if chosen:
                if action:
                    problem = "only one of move, set position, pause, pen or end is allowed on a line"
                    break
                action = chosen
        if problem:
            error(problem)
            continue
        if left_out and not action:  # an M code's values belong to it
            program.skipped += 1
            relative, motion = new_relative, new_motion
            continue
        if not commands and values:  # e.g. just "X10": carry on with the last G0 or G1
            action = "move"

        zed = "Z" if pen else ""
        allowed = {"move": axes + "F" + zed, "set": axes + zed, "pause": "PS", "pen": "S"}.get(action, "")
        if action == "set" and "L" in values:
            allowed += "LP"
        extra = [letter for letter in values if letter not in allowed]
        if extra and x_only and action in ("move", "set"):
            if any(letter not in others for letter in extra):
                extra = [letter for letter in extra if letter not in others]
            else:
                extra, left_out = [], True
        if extra:
            unused = [letter for letter in extra if letter in others]
            only = "Only X and Y can move (see X/Y only)" if y else "Only X can move (see X only)"
            error(f"{unused[0]} isn't supported. {only}" if unused
                  else f"{extra[0]} doesn't belong on this line")
            continue
        if "F" in values and not values["F"] > 0:
            error("F must be more than 0")
            continue
        relative, motion = new_relative, new_motion
        program.skipped += left_out

        def set_pen(down):
            nonlocal pen_is_down, job
            if down != pen_is_down:
                pen_is_down = down
                job.pen = "down" if down else "up"
                program.jobs.append(job)
                job = Job()

        if action == "end":
            program.end_line = number
            break
        if action == "set":
            if any(axis in values for axis in axes) or (pen and "Z" in values):
                for i, axis in enumerate(axes):
                    if axis in values:
                        offset[i] = position[i] - values[axis]
                if pen and "Z" in values:
                    z = values["Z"]
            elif not x_only:
                error(f"{' or '.join(axes)} is missing")
        elif action == "pen":
            set_pen(lower and not ("S" in values and values["S"] == 0))
        elif action == "pause":
            if len(values) != 1 or min(values.values()) < 0:
                error("G4 needs either P (milliseconds) or S (seconds), 0 or more")
                continue
            seconds = values["P"] / 1000 if "P" in values else values["S"]
            if seconds > 3600:
                error("the longest pause is an hour")
                continue
            job.pause = seconds
            program.jobs.append(job)
            job = Job()
        elif action == "move":
            if "F" in values:
                feed = F(values["F"] / 60)
            if pen and "Z" in values:
                z = z + values["Z"] if relative else values["Z"]
                set_pen(z <= 0)
            if not any(axis in values for axis in axes):
                continue
            if motion is None:
                error("there's no G0 or G1 yet")
                continue
            if feed is None and motion == 1:
                error("G1 needs an F (mm/min) first")
                continue
            target = [position[i] if axis not in values else
                      position[i] + values[axis] if relative else values[axis] + offset[i]
                      for i, axis in enumerate(axes)]
            start = list(position)
            linear = not kinematics or kinematics.linear()
            pieces = 1 if linear else max(1, kinematics.segments(start, target))
            if max_segments:
                pieces = min(pieces, max_segments)
            last_motors = None if linear else kinematics.to_motors(start)
            if not linear and last_motors is None:
                error("this point can't be reached")
                continue
            for piece in range(1, pieces + 1):
                end = target if piece == pieces else [f + (t - f) * piece / pieces for f, t in zip(start, target)]
                motors = [F(e) for e in end] if linear else kinematics.to_motors(end)
                if motors is None:
                    error("this point can't be reached")
                    break
                new_planned = [int(np.rint(t * k)) for t, k in zip(motors, per_mm)]  # as nearbyint
                steps = [n - p for n, p in zip(new_planned, planned)]
                if any(abs(s) > longest for s in steps):
                    error(f"this move is too long (the limit is {longest / float(max(per_mm)):,.0f} mm)")
                    break
                # The most the path can go without any axis going over its own max speed
                mm = [F(s) / k for s, k in zip(steps, per_mm)]
                length = np.sqrt(mm[0] * mm[0] + mm[1] * mm[1]) if y else abs(mm[0])
                cap = min((t * length / abs(d) for t, d in zip(tops, mm) if d), default=tops[0])
                if path_speed:
                    cap = min(cap, F(path_speed))
                # Along the motors' path, F is faster or slower than along the drawn line.
                ratio = F(1)
                if not linear:
                    drawn = travelled = F(0)
                    for e, p, m, last in zip(end, position, motors, last_motors):
                        along = F(e - p)
                        drawn += along * along
                        travelled += (m - last) * (m - last)
                    if drawn > 0:
                        ratio = np.sqrt(travelled / drawn)
                speed = (cap if feed is None else feed * ratio) * per_mm[0]
                if speed < 1:
                    error("F is too slow (under 1 microstep/s)")
                    break
                moving = any(abs(t - p) > 1e-9 for t, p in zip(end, position))
                position = list(end)
                last_motors = motors
                if not any(steps):
                    program.too_short += moving
                    continue
                limit = min(cap * per_mm[0], F(PICO_MAX_PATH_SPEED)) if y else top
                if speed > limit * F(1 + 1e-5):  # a rounding's worth over isn't slowed
                    program.slowed.append(number)
                planned = new_planned
                job.moves.append((*steps, float(min(speed, limit))))
    if job.moves:
        program.jobs.append(job)
    program.end = planned[0] / steps_per_mm
    if y:
        program.end_y = planned[1] / y[0]
    return program


def estimate(program, accel, y_weight=1.0, corner=0.0):
    """Returns (seconds, top speed in microsteps/s), from rest to rest for each job.
    It assumes every move is known in advance, so very short, fast moves can take longer.
    X/Y moves: speeds and accel along the path in X microsteps, corners as the Pico does."""
    seconds = top = 0.0
    corner2 = corner * corner * (math.sqrt(2) - 1)
    for job in program.jobs:
        seconds += job.pause
        # (length, direction, speed) along the path
        path = []
        for move in job.moves:
            d = (move[0],) if len(move) == 2 else (move[0], y_weight * move[1])
            length = math.hypot(*d)
            path.append((length, [x / length for x in d], move[-1]))
        entry = [0.0] * (len(path) + 1)  # squared speed at the start of each move
        for i in range(1, len(path)):
            dot = sum(a * b for a, b in zip(path[i][1], path[i - 1][1]))
            limit = min(path[i][2], path[i - 1][2]) ** 2
            if dot < 0.999999:
                half = math.sqrt(max(0.0, 0.5 * (1 + dot)))
                limit = min(limit, 0.0 if half < 1e-4 else corner2 * half / (1 - half))
            entry[i] = limit
        for i in range(len(path) - 1, -1, -1):
            entry[i] = min(entry[i], entry[i + 1] + 2 * accel * path[i][0])
        for i, (length, _direction, speed) in enumerate(path):
            entry[i + 1] = min(entry[i + 1], entry[i] + 2 * accel * length)
            first, last = entry[i], entry[i + 1]
            peak = max(min(speed * speed, accel * length + (first + last) / 2), first, last)
            flat = max(0.0, length - (2 * peak - first - last) / (2 * accel))
            root = math.sqrt(peak)
            seconds += (2 * root - math.sqrt(first) - math.sqrt(last)) / accel + flat / root
            top = max(top, root)
    return seconds, top
