#!/usr/bin/env python3
"""Dry-run tests on a connected Pico. The driver stays disabled throughout."""
import json
import sys
import time

import serial
from serial.tools import list_ports


def find_port():
    ports = [p.device for p in list_ports.comports() if p.vid == 0x2E8A]
    if len(ports) != 1:
        sys.exit(f"expected one Pico serial port, found {ports}")
    return ports[0]


class Pico:
    def __init__(self, port):
        self.s = serial.Serial(port, 115200, timeout=0.2)
        time.sleep(0.3)
        self.s.reset_input_buffer()

    def wait_for(self, *types, timeout=3.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            line = self.s.readline()
            if line.strip():
                message = json.loads(line)
                if message["type"] in types:
                    return message
        raise TimeoutError(f"no {types} message")

    def send(self, command):
        self.s.write((command + "\n").encode())
        return self.wait_for("ok", "error", "status", "params")

    def ok(self, command):
        reply = self.send(command)
        assert reply["type"] != "error", (command, reply)
        return reply

    def settings(self, speed=6000, accel=8000, start=80, batch_us=2000, queue_us=20000):
        for name, value in locals().copy().items():
            if name != "self":
                self.ok(f"set {name} {value}")


def main():
    pico = Pico(sys.argv[1] if len(sys.argv) > 1 else find_port())
    status = pico.ok("status")
    assert not status["enabled"] and not status["moving"], status
    assert pico.send("move 10")["type"] == "error", "move must be refused while disabled"
    assert pico.send("bench 100 1000")["type"] == "error", "bench must be refused unless dry"
    assert pico.send("bench 3 1000 fast")["type"] == "error", "fast must be refused unless dry"
    assert pico.send("spin 1000")["type"] == "error", "spin must be refused unless dry"
    pico.ok("dry on")
    assert pico.send("enable")["type"] == "error", "enable must be refused in dry run"
    pico.ok("zero")
    position = 0

    def run(label, steps, command="move", **settings):
        nonlocal position
        pico.settings(**settings)
        pico.ok(f"{command} {steps}")
        f = pico.wait_for("finished", timeout=30)
        position += steps
        error = f["elapsed_us"] - f["planned_us"]
        print(f"{label:32} {f['result']:9} edges={f['emitted_steps']:8} "
              f"planned={f['planned_us'] / 1e6:.6f}s  measured-planned={error:+d}us")
        assert f["result"] == "complete" and f["emitted_steps"] == abs(steps), f
        assert f["position"] == position, f
        # The end is detected by a 1 ms poll that needs up to two passes.
        assert -100 <= error <= 2500, f

    run("original move", 25600)
    run("reverse", -25600)
    run("one step", 1)
    run("seven steps back", -7)
    run("constant 6k/s", 6000, "move_const")
    run("0.5 ms batches", 25600, batch_us=500)
    run("20 ms batches", 25600, batch_us=20000)
    run("83 ms batches", 25600, batch_us=83000)
    run("100 ms batches", -25600, batch_us=100000)
    run("50k/s", 100000, speed=50000, accel=100000)
    run("150k/s constant, 10 s", 1500000, "move_const", speed=150000)
    run("150k/s, 0.5 ms, short queue", -300000, speed=150000, accel=500000,
        batch_us=500, queue_us=5000)

    pico.settings(speed=20000, accel=50000)
    pico.ok("move 1000000")
    for _ in range(300):  # USB traffic during motion
        assert pico.ok("status")["moving"]
    assert pico.send("move 5")["type"] == "error"
    assert pico.send("disable")["type"] == "error"
    pico.ok("stop")
    f = pico.wait_for("finished", timeout=5)
    print("stop under USB load:", f["result"], f["emitted_steps"], "edges")
    assert f["result"] == "stopped" and f["emitted_steps"] == f["planned_steps"] < 1000000, f
    position += f["emitted_steps"]

    for i in range(20):  # abort, then check the generator still works
        pico.ok("move 1000000")
        time.sleep(0.02 + 0.007 * i)
        pico.ok("abort")
        f = pico.wait_for("finished")
        assert f["result"] == "aborted" and not f["position_certain"], f
        position += f["emitted_steps"]
        assert f["position"] == position, f
        time.sleep(0.03)
        assert pico.ok("status")["position"] == position, "pulses continued after abort"
        pico.ok("move 500")
        f = pico.wait_for("finished")
        position += 500
        assert f["result"] == "complete" and f["position"] == position, f
    print("20 abort-and-restart cycles passed")

    for bad in ("bench 4 1000", "bench 2 1000 fast", "bench 5 1000 other", "spin 0", "spin 10 x"):
        assert pico.send(bad)["type"] == "error", bad

    pico.settings()
    pico.ok("dry off")
    # Benchmark batch sizes must never reach an enabled driver.
    pico.ok("set batch_steps 1")
    assert pico.send("move 10")["type"] == "error"
    pico.ok("set batch_steps 0")
    assert not pico.ok("status")["enabled"]
    print("ALL PASSED. Driver was never enabled.")


if __name__ == "__main__":
    main()
