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
        return self.wait_for("ok", "error", "status", "params", "joined")

    def ok(self, command):
        reply = self.send(command)
        assert reply["type"] != "error", (command, reply)
        return reply

    def settings(self, speed=6000, accel=8000, start=80, batch_us=2000, queue_us=20000,
                 a2=0, limit_us=10, cores=1):
        for name, value in locals().copy().items():
            if name != "self":
                self.ok(f"set {name} {value}")


def main():
    pico = Pico(sys.argv[1] if len(sys.argv) > 1 else find_port())
    status = pico.ok("status")
    assert not status["enabled"] and not status["moving"], status
    pico.ok("dry off")
    pico.ok("driver a4988")  # these tests are for the STEP/DIR programs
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
              f"planned={f['planned_us'] / 1e6:.6f}s  measured-planned={error:+d}us  "
              f"packets={f['planned_packets']}")
        assert f["late_steps"] == 0, f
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

    run("A2 original move", 25600, a2=1)
    run("A2 reverse, 2 us", -25600, a2=1, limit_us=2)
    run("normal again after A2", 25600)
    run("A2 one step", 1, a2=1)
    run("A2 seven steps back", -7, a2=1)
    run("A2 constant 6k/s", 6000, "move_const", a2=1)
    run("A2 25 us", -25600, a2=1, limit_us=25)
    run("A2 50k/s, 5 us", 100000, speed=50000, accel=100000, a2=1, limit_us=5)
    run("A2 150k/s constant, 10 s", 1500000, "move_const", speed=150000, a2=1)
    for limit_us in (1, 10, 25):
        run(f"A2 150k/s, 2M accel, {limit_us} us", -300000, speed=150000, accel=2000000,
            queue_us=5000, a2=1, limit_us=limit_us)

    for a2 in (0, 1):
        name = "A2" if a2 else "normal"
        pico.settings(speed=20000, accel=50000, a2=a2)
        pico.ok("move 1000000")
        for _ in range(300):  # USB traffic during motion
            assert pico.ok("status")["moving"]
        assert pico.send("move 5")["type"] == "error"
        assert pico.send("disable")["type"] == "error"
        pico.ok("stop")
        f = pico.wait_for("finished", timeout=5)
        print(f"{name}: stop under USB load:", f["result"], f["emitted_steps"], "edges")
        assert f["result"] == "stopped" and f["late_steps"] == 0, f
        assert f["emitted_steps"] == f["planned_steps"] < 1000000, f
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
        print(f"{name}: 20 abort-and-restart cycles passed")

    # A2: Stop takes back unsent packets and plans a new ramp. It must not run dry.
    results = {}
    for i in range(60):
        speed, accel = ((2000, 8000), (20000, 50000), (50000, 200000), (150000, 2000000))[i % 4]
        command = "move_const" if i % 15 == 14 else "move"
        steps = (1000000, speed // 5)[i % 5 == 4]  # some are nearly finished
        pico.settings(speed=speed, accel=accel, a2=1, limit_us=(1, 10, 25)[i % 3],
                      queue_us=(5000, 20000, 100000)[i // 4 % 3])
        pico.ok(f"{command} {steps}")
        time.sleep(0.005 + 0.0113 * (i * 7 % 30))
        # If the move has already ended, "finished" comes before the reply to stop.
        pico.s.write(b"stop\n")
        seen = {}
        while len(seen) < 2:
            m = pico.wait_for("ok", "error", "finished", timeout=10)
            assert m["type"] != "error", (i, m)
            seen[m["type"]] = m
        f = seen["finished"]
        position += f["emitted_steps"]
        assert f["result"] in ("stopped", "complete"), f
        assert f["emitted_steps"] == f["planned_steps"] <= steps and f["position"] == position, f
        assert f["late_steps"] == 0 and -100 <= f["elapsed_us"] - f["planned_us"] <= 2500, f
        results[f["result"]] = results.get(f["result"], 0) + 1
    print("60 A2 stops passed:", results)
    assert results.get("stopped", 0) >= 40, results

    for bad in ("set cores 0", "set cores 3", "set cores 1.5", "set a2 2", "set a2 0.5", "set limit_us 0.9", "set limit_us 26"):
        assert pico.send(bad)["type"] == "error", bad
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
