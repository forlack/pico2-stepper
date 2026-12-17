#!/usr/bin/env python3
"""The Grbl protocol on a simulated ESP32 (build-test/sim_board), with grbl_send.py as the
sender: banner, $ commands, character-counted streaming, status reports, feed hold and resume
(every step made exactly once), jogs and jog cancel, M2, errors, Ctrl-X, and the switch to the
dashboard's JSON protocol and back. No board; ~1 minute."""
import json
import math
import sys
import tempfile
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))
import gcode
import machine
from grbl_send import GrblLink
from sim_test import SIM, Sim, servo

ROOT = HERE.parents[1]
CONFIG = ROOT / "machines" / "wall-plotter" / "esp32-wall-plotter.cfg"
DRAWINGS = ROOT / "machines" / "wall-plotter" / "gcode"
LEFT, RIGHT = "25,26,27,14", "16,17,18,19"


def plan(text, m):
    """The moves the board should make, as the PC's check plans them."""
    wall = gcode.WallPlotter(m.wall.left, m.wall.right, m.wall.segment)
    spm, y_spm = m.x.steps_per_mm, m.y.steps_per_mm
    return gcode.parse(text, spm, m.max_velocity, 0, False, (y_spm, m.max_velocity, 0), m.max_velocity,
                       kinematics=wall, max_segments=126, pen=True)


def json_reply(link, line):
    """A JSON command: the board switches protocol for it."""
    link.write((line + "\n").encode())
    end = time.monotonic() + 3
    while time.monotonic() < end:
        reply = link.lines.get(timeout=3)
        if reply.startswith("{"):
            return json.loads(reply)
    raise TimeoutError(line)


def main():
    if not SIM.exists():
        sys.exit(f"build {SIM} first: ./test.sh")
    folder = tempfile.TemporaryDirectory()
    sim = Sim(folder.name, Path(folder.name) / "flash.bin")
    try:
        run(sim)
    finally:
        sim.stop()
    print("Grbl tests passed (banner, $ commands, streaming, hold and resume, jog, M2, errors, reset, "
          "protocol switching)")


def run(sim):
    link = GrblLink(sim.port)  # Ctrl-X, then the banner

    # No machine yet: Alarm, and G-code is refused.
    assert link.query()["state"] == "Alarm"
    reply, before = link.command("G0 X1")
    assert reply == "error:20" and "no machine config" in before[0], (reply, before)
    reply, before = link.command("$I")
    assert reply == "ok" and before[0].startswith("[VER:1.1h"), before
    assert before[1] == "[OPT:,255,4096]" and link.rx_buffer == 4095, (before, link.rx_buffer)

    # The dashboard's protocol gives it a machine (the wall plotter), then Ctrl-X: Grbl again.
    m = machine.load(CONFIG, "esp32")
    assert json_reply(link, f"axes {m.words()}")["type"] == "params"
    assert link.reset().startswith("Grbl 1.1")
    status = link.query()
    assert status["state"] == "Idle" and status["mpos"] == [0, 0, 5], status  # pen up: Z5

    # $ commands
    reply, before = link.command("$$")
    settings = dict(line.split("=") for line in before)
    assert reply == "ok" and abs(float(settings["$100"]) - m.x.steps_per_mm) < 1e-3, settings
    assert float(settings["$110"]) == 15 * 60 and float(settings["$120"]) == 30
    assert link.command("$G")[1][0].startswith("[GC:G0 G54 G17 G21 G90")
    assert link.command("$#")[0] == "ok"
    assert link.command("$X")[0] == "ok"
    assert link.command("$MD")[0] == "ok" and link.command("$ME")[0] == "ok"  # FluidNC's motors off, on
    assert link.query()["bf"] == "512,4096", link.status  # Grbl's Bf: free moves, free input
    assert link.command("$H")[0] == "error:5"
    assert link.command("$100=5")[0] == "error:3"
    assert link.command("")[0] == "ok" and link.command("(a comment)")[0] == "ok"

    assert link.command("$MD")[0] == "ok"  # motors off: the next G-code turns them on again
    # A drawing, streamed with character counting as UGS does (127 bytes): every line ok, each
    # cord's steps as planned.
    text = (DRAWINGS / "02-square.gcode").read_text()
    lines = text.splitlines()
    before = len(sim.coil_steps(LEFT)), len(sim.coil_steps(RIGHT))
    pens = len(servo(sim))
    assert link.stream(lines, rx_buffer=127) == []
    status = link.wait_idle()
    assert status["mpos"][:2] == [0, 0], status
    expected = plan(text, m)
    made = len(sim.coil_steps(LEFT)) - before[0], len(sim.coil_steps(RIGHT)) - before[1]
    assert made == (sum(abs(v[0]) for v in expected.moves), sum(abs(v[1]) for v in expected.moves)), made
    assert [us for _, us in servo(sim)[pens:]] == [1500, 1250]

    # Feed hold in the middle of the spiral: Hold:0 while braking, Hold:1 stopped, no steps
    # while held, then resume. Every step is made exactly once: the same counts as unbroken.
    text = (DRAWINGS / "06-spiral.gcode").read_text()
    before = len(sim.coil_steps(LEFT)), len(sim.coil_steps(RIGHT))
    lines = text.splitlines()
    # The whole spiral fits in the board's queue, so the lines are all taken at once.
    assert link.stream(lines) == []
    time.sleep(1.5)
    assert link.query()["state"] == "Run"
    link.write(b"!")
    states = []
    for _ in range(40):
        states.append(link.query()["state"])
        if states[-1] == "Hold:1":
            break
        time.sleep(0.05)
    assert states[0] == "Hold:0" and states[-1] == "Hold:1", states
    steps = len(sim.coil_steps(LEFT)) + len(sim.coil_steps(RIGHT))
    time.sleep(0.5)
    assert len(sim.coil_steps(LEFT)) + len(sim.coil_steps(RIGHT)) == steps, "steps while held"
    assert link.command("G4 P1")[0] == "ok", "lines are still taken while held"
    link.write(b"~")
    status = link.wait_idle()
    assert status["mpos"][:2] == [0, 0], status
    expected = plan(text, m)
    made = len(sim.coil_steps(LEFT)) - before[0], len(sim.coil_steps(RIGHT)) - before[1]
    want = sum(abs(v[0]) for v in expected.moves), sum(abs(v[1]) for v in expected.moves)
    assert made == want, f"made {made}, planned {want}: a hold lost or repeated steps"

    # The board's whole buffer ($I: 4096): a 70 mm circle of 2000 lines (44 KB) is far more
    # than the runner and planner take, so the input buffer fills. A feed hold sent then must
    # act at once (realtime characters are never stuck behind waiting lines), and every step
    # is still made once.
    r = 70 / (2 * math.pi)
    text = "G90 G1 F600\n" + "".join(
        f"G1 X{r * math.sin(2 * math.pi * i / 2000):.3f} Y{r * math.cos(2 * math.pi * i / 2000) - r:.3f}\n"
        for i in range(1, 2001)) + "M2\n"
    before = len(sim.coil_steps(LEFT)), len(sim.coil_steps(RIGHT))
    lowest = [4096]
    hold = {}

    def watch(sent, done, status):
        if not status:
            return
        lowest[0] = min(lowest[0], int(status["bf"].split(",")[1]))
        if "sent" not in hold and lowest[0] < 4096 - 3000:
            link.write(b"!")
            hold["sent"] = time.monotonic()
        elif "sent" in hold and "seen" not in hold and status["state"].startswith("Hold"):
            hold["seen"] = time.monotonic()
        elif "seen" in hold and "resumed" not in hold and status["state"] == "Hold:1":
            link.write(b"~")
            hold["resumed"] = True

    assert link.stream(text.splitlines(), watch, poll=0.05) == []
    assert link.wait_idle()["mpos"][:2] == [0, 0]
    assert lowest[0] < 4096 - 3000, f"at most {4096 - lowest[0]} bytes waited in the board"  # UGS: 127
    assert "resumed" in hold and hold["seen"] - hold["sent"] < 0.3, hold
    expected = plan(text, m)
    made = len(sim.coil_steps(LEFT)) - before[0], len(sim.coil_steps(RIGHT)) - before[1]
    assert made == (sum(abs(v[0]) for v in expected.moves), sum(abs(v[1]) for v in expected.moves)), made

    # Modes carry on between lines; M2 resets them.
    assert link.command("G91")[0] == "ok"
    assert link.command("G0 X5")[0] == "ok"
    assert link.command("G0 X5")[0] == "ok"
    assert abs(link.wait_idle()["mpos"][0] - 10) < 0.02
    assert link.command("M2")[0] == "ok"
    assert link.command("G0 X0 Y0")[0] == "ok"  # absolute again
    assert link.wait_idle()["mpos"][:2] == [0, 0]

    # Jog: G91 and F only for the jog; then jog cancel stops a long one, and G-code carries
    # on from where it stopped.
    assert link.command("G90 G1 F300")[0] == "ok"
    assert link.command("$J=G91 X4 Y-3 F600")[0] == "ok"
    status = link.wait_idle()
    assert abs(status["mpos"][0] - 4) < 0.02 and abs(status["mpos"][1] + 3) < 0.02, status
    assert link.command("$G")[1][0].startswith("[GC:G1 G54 G17 G21 G90"), "the jog left the modes alone"
    assert link.command("$J=X0 Y0")[0] == "error:22"  # a jog needs F
    assert link.command("$J=G91 Y-200 F600")[0] == "ok"
    time.sleep(0.6)
    assert link.query()["state"] == "Jog"
    link.write(b"\x85")
    status = link.wait_idle()
    assert -200 < status["mpos"][1] < -3, status
    assert link.command("G0 X0 Y0")[0] == "ok"
    assert link.wait_idle()["mpos"][:2] == [0, 0]

    # Errors: the parser's message, then Grbl's number.
    reply, before = link.command("G28")
    assert reply == "error:20" and "home switch" in before[0], before
    assert link.command("G0 X0 Y500")[0] == "error:33"  # above the anchors
    assert link.command("G1 X1")[0] in ("ok", "error:22")

    # Ctrl-X while moving: it stops (braking, so the position stays right) and says hello.
    assert link.command("G0 X40 Y-40")[0] == "ok"
    time.sleep(0.5)
    link.reset()
    status = link.wait_idle()
    assert status["mpos"] != [0, 0, 5]
    assert link.command("G0 X0 Y0")[0] == "ok"
    assert link.wait_idle()["mpos"][:2] == [0, 0]

    # The dashboard's first line switches to JSON, and G-code switches back.
    reply = json_reply(link, "#" * 300)
    assert reply == {"type": "error", "message": "line too long"}, reply
    reply = json_reply(link, "status")
    assert reply["type"] == "status", reply
    reply, _ = link.command("G0 X1")
    assert reply == "ok" and abs(link.wait_idle()["mpos"][0] - 1) < 0.02
    link.close()


if __name__ == "__main__":
    main()
