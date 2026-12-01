"""Simple one-axis G-code. Turns text into joined moves for the Pico. No window code.

  G0 / G1 X.. F..   move. F is mm/min and stays set. Before any F, G0 uses the max
                    speed, and G1 is an error
  G90 / G91         absolute (the default) or relative positions
  G92 X..           call the current position X. Only lasts for this run. G10 L20 X..
                    does the same
  G4 P.. or S..     pause for P milliseconds or S seconds
  G21               millimetres. This is the default, and the only choice
  M2 / M30          end of the program

Anything else is an error, so nothing is skipped without saying so. With x_only, other
axes, M codes and $ commands are skipped and counted, so files for bigger machines can be tried.
"""
import math
import re
from dataclasses import dataclass, field

PICO_MAX_SPEED = 150_000  # microsteps/s
PICO_MAX_ACCEL = 2_000_000
PICO_MAX_STEPS = 16_000_000  # in one joined move
MAX_ERRORS = 20

WORD = re.compile(r"([A-Z])\s*([-+]?(?:\d+\.?\d*|\.\d+))\s*")
MOTION = {0: "G0", 1: "G1"}


@dataclass
class Job:
    """Moves joined together, then a pause at rest."""
    moves: list = field(default_factory=list)  # (microsteps, microsteps/s)
    pause: float = 0.0  # seconds


@dataclass
class Program:
    jobs: list = field(default_factory=list)
    errors: list = field(default_factory=list)   # (line number, message)
    slowed: list = field(default_factory=list)   # line numbers over the max speed
    skipped: int = 0    # x_only: lines that had something left out
    too_short: int = 0  # moves under a microstep. Their distance is kept for the next one
    end: float = 0.0    # where X finishes, in mm, ignoring G92

    @property
    def moves(self):
        return [move for job in self.jobs for move in job.moves]


def strip_comments(line):
    """Returns the line without comments, or None if a bracket isn't closed."""
    line = re.sub(r"\([^()]*\)", " ", line.split(";")[0])
    return None if "(" in line or ")" in line else line


def parse(text, steps_per_mm, max_speed, start_steps=0, x_only=False):
    """steps_per_mm: microsteps per mm. max_speed: mm/s. start_steps: where X is now."""
    program = Program()
    job = Job()
    top = min(max_speed * steps_per_mm, PICO_MAX_SPEED)
    relative = False
    motion = None
    feed = None                        # mm/s
    position = start_steps / steps_per_mm  # exact mm, so rounding never adds up
    planned = start_steps              # whole microsteps sent so far
    offset = 0.0                       # G92: the X the program uses = position - offset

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

        allowed = {"move": "XF", "set": "X", "pause": "PS"}.get(action, "")
        if action == "set" and "L" in values:
            allowed += "LP"
        extra = [letter for letter in values if letter not in allowed]
        if extra and x_only and action in ("move", "set"):
            if any(letter not in "YZEABCUVW" for letter in extra):
                extra = [letter for letter in extra if letter not in "YZEABCUVW"]
            else:
                extra, left_out = [], True
        if extra:
            axes = [letter for letter in extra if letter in "YZEABCUVW"]
            error(f"{axes[0]} isn't supported. Only X can move (see X only)" if axes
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
            if "X" in values:
                offset = position - values["X"]
            elif not x_only:
                error("X is missing")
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
            if "X" not in values:
                continue
            if motion is None:
                error("there's no G0 or G1 yet")
                continue
            if feed is None and motion == 1:
                error("G1 needs an F (mm/min) first")
                continue
            target = position + values["X"] if relative else values["X"] + offset
            new_planned = round(target * steps_per_mm)
            steps = new_planned - planned
            if abs(steps) > PICO_MAX_STEPS:
                error(f"this move is too long (the limit is {PICO_MAX_STEPS / steps_per_mm:,.0f} mm)")
                continue
            speed = top if feed is None else feed * steps_per_mm
            if speed < 1:
                error("F is too slow (under 1 microstep/s)")
                continue
            moving = abs(target - position) > 1e-9
            position = target
            if steps == 0:
                program.too_short += moving
                continue
            if speed > top * (1 + 1e-9):
                program.slowed.append(number)
            planned = new_planned
            job.moves.append((steps, min(speed, top)))
    if job.moves:
        program.jobs.append(job)
    program.end = planned / steps_per_mm
    return program


def estimate(program, accel):
    """Returns (seconds, top speed in microsteps/s), from rest to rest for each job.
    It assumes every move is known in advance, so very short, fast moves can take longer."""
    seconds = top = 0.0
    for job in program.jobs:
        seconds += job.pause
        moves = job.moves
        entry = [0.0] * (len(moves) + 1)  # squared speed at the start of each move
        for i in range(1, len(moves)):
            if (moves[i][0] > 0) == (moves[i - 1][0] > 0):
                entry[i] = min(moves[i][1], moves[i - 1][1]) ** 2
        for i in range(len(moves) - 1, -1, -1):
            entry[i] = min(entry[i], entry[i + 1] + 2 * accel * abs(moves[i][0]))
        for i, (steps, speed) in enumerate(moves):
            length = abs(steps)
            entry[i + 1] = min(entry[i + 1], entry[i] + 2 * accel * length)
            first, last = entry[i], entry[i + 1]
            peak = max(min(speed * speed, accel * length + (first + last) / 2), first, last)
            flat = max(0.0, length - (2 * peak - first - last) / (2 * accel))
            root = math.sqrt(peak)
            seconds += (2 * root - math.sqrt(first) - math.sqrt(last)) / accel + flat / root
            top = max(top, root)
    return seconds, top
