"""Simple G-code for X, or X and Y. Turns text into joined moves for the Pico. No window code.

  G0 / G1 X.. Y.. F..  move (Y only in X/Y mode). F is mm/min and stays set. Before any F, G0 uses the max
                    speed, and G1 is an error
  G90 / G91         absolute (the default) or relative positions
  G92 X.. Y..       call the current position X (and Y). Only lasts for this run. G10 L20 X..
                    does the same
  G4 P.. or S..     pause for P milliseconds or S seconds
  G21               millimetres. This is the default, and the only choice
  M2 / M30          end of the program

Anything else is an error, so nothing is skipped without saying so. With x_only, other
axes, M codes and $ commands are skipped and counted, so files for bigger machines can be tried.

In X/Y mode the planner works along the path in X microsteps: one Y microstep counts as
weight = X microsteps per mm / Y microsteps per mm. Speeds and accel are in those units.
"""
import math
import re
from dataclasses import dataclass, field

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
    """Moves joined together, then a pause at rest."""
    # (microsteps, microsteps/s), or in X/Y mode (X microsteps, Y microsteps, path speed)
    moves: list = field(default_factory=list)
    pause: float = 0.0  # seconds


@dataclass
class Program:
    jobs: list = field(default_factory=list)
    errors: list = field(default_factory=list)   # (line number, message)
    slowed: list = field(default_factory=list)   # line numbers over the max speed
    skipped: int = 0    # x_only: lines that had something left out
    too_short: int = 0  # moves under a microstep. Their distance is kept for the next one
    end: float = 0.0    # where X finishes, in mm, ignoring G92
    end_y: float = 0.0  # and Y, in X/Y mode

    @property
    def moves(self):
        return [move for job in self.jobs for move in job.moves]


def strip_comments(line):
    """Returns the line without comments, or None if a bracket isn't closed."""
    line = re.sub(r"\([^()]*\)", " ", line.split(";")[0])
    return None if "(" in line or ")" in line else line


def weight(steps_per_mm, y_steps_per_mm):
    """X microsteps per Y microstep of travel."""
    return steps_per_mm / y_steps_per_mm


def parse(text, steps_per_mm, max_speed, start_steps=0, x_only=False, y=None, path_speed=None):
    """steps_per_mm: microsteps per mm. max_speed: mm/s. start_steps: where X is now.
    y: (microsteps per mm, max speed in mm/s, where Y is now) for X/Y moves. Each move is
    then slowed so neither axis goes over its own max speed. path_speed: the most along the
    path in mm/s (the config's [printer] max_velocity)."""
    program = Program()
    job = Job()
    axes = "XY" if y else "X"
    per_mm = [steps_per_mm] + ([y[0]] if y else [])
    starts = [start_steps] + ([y[2]] if y else [])
    # mm/s for each axis
    tops = [min(v * k, PICO_MAX_SPEED) / k for v, k in zip([max_speed] + ([y[1]] if y else []), per_mm)]
    top = tops[0] * steps_per_mm
    longest = PICO_MAX_XY_STEPS if y else PICO_MAX_STEPS
    others = "".join(letter for letter in OTHER_AXES if letter not in axes)
    relative = False
    motion = None
    feed = None                        # mm/s
    position = [s / k for s, k in zip(starts, per_mm)]  # exact mm, so rounding never adds up
    planned = list(starts)             # whole microsteps sent so far
    offset = [0.0] * len(axes)         # G92: what the program uses = position - offset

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
        action = None  # "move", "set", "pause" or "end"
        new_relative, new_motion, problem = relative, motion, None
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
                    problem = "only one of move, set position, pause or end is allowed on a line"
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

        allowed = {"move": axes + "F", "set": axes, "pause": "PS"}.get(action, "")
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

        if action == "end":
            break
        if action == "set":
            if any(axis in values for axis in axes):
                for i, axis in enumerate(axes):
                    if axis in values:
                        offset[i] = position[i] - values[axis]
            elif not x_only:
                error(f"{' or '.join(axes)} is missing")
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
                feed = values["F"] / 60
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
            new_planned = [round(t * k) for t, k in zip(target, per_mm)]
            steps = [n - p for n, p in zip(new_planned, planned)]
            if any(abs(s) > longest for s in steps):
                error(f"this move is too long (the limit is {longest / max(per_mm):,.0f} mm)")
                continue
            # The most the path can go without any axis going over its own max speed
            mm = [s / k for s, k in zip(steps, per_mm)]
            length = math.hypot(*mm)
            cap = min((t * length / abs(d) for t, d in zip(tops, mm) if d), default=tops[0])
            if path_speed:
                cap = min(cap, path_speed)
            speed = (cap if feed is None else feed) * steps_per_mm
            if speed < 1:
                error("F is too slow (under 1 microstep/s)")
                continue
            moving = any(abs(t - p) > 1e-9 for t, p in zip(target, position))
            position = target
            if not any(steps):
                program.too_short += moving
                continue
            limit = min(cap * steps_per_mm, PICO_MAX_PATH_SPEED) if y else top
            if speed > limit * (1 + 1e-9):
                program.slowed.append(number)
            planned = new_planned
            job.moves.append((*steps, min(speed, limit)))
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
