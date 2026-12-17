#!/usr/bin/env python3
"""Dry-run tests of joined moves on a connected Pico. The driver stays disabled.

Usage: joined_test.py [--cores 1|2] [--port PORT]   (about 4 minutes)"""
import argparse
import json
import random
import time

from hardware_test import Pico, find_port


class JoinedPico(Pico):
    """Keeps "finished" messages, which can arrive before the reply to a command."""

    def __init__(self, port, cores):
        self.finished = []
        self.cores = cores
        super().__init__(port)

    def settings(self, **values):
        super().settings(cores=self.cores, **values)

    def wait_for(self, *types, timeout=3.0):
        end = time.monotonic() + timeout
        buffer = b""
        while time.monotonic() < end:
            buffer += self.s.readline()
            if not buffer.endswith(b"\n"):
                continue
            line, buffer = buffer, b""
            if not line.strip():
                continue
            message = json.loads(line)
            if message["type"] in types:
                return message
            if message["type"] == "finished":
                self.finished.append(message)
        raise TimeoutError(f"no {types} message")

    def begin(self):
        assert not self.finished, self.finished
        self.ok("join begin")

    def add(self, moves):
        """Send moves as space allows. Stops early if the job has ended."""
        free = self.ok("status")["free_moves"]
        i = 0
        while i < len(moves) and not self.finished:
            n = min(5, free, len(moves) - i)
            if n == 0:
                time.sleep(0.002)
                free = self.ok("status")["free_moves"]
                continue
            reply = self.send("j " + " ".join(f"{s} {v:.6g}" for s, v in moves[i:i + n]))
            assert reply["type"] == "joined", (reply, i)
            free = reply["free_moves"]
            i += n
        return i

    def result(self, timeout=60):
        """Wait for the end, asking for the status so the Pico knows we're here."""
        end = time.monotonic() + timeout
        while not self.finished:
            assert time.monotonic() < end, "never finished"
            self.ok("status")
            time.sleep(0.02)
        return self.finished.pop(0)


def walk(moves, count):
    """Where `count` steps along the moves leads."""
    position = 0
    for steps, _speed in moves:
        n = min(abs(steps), count)
        position += n if steps > 0 else -n
        count -= n
        if not count:
            break
    assert count == 0, "more steps than there were in the moves"
    return position


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--cores", type=int, choices=(1, 2), default=1)
    parser.add_argument("--port")
    args = parser.parse_args()
    pico = JoinedPico(args.port or find_port(), args.cores)
    status = pico.ok("status")
    assert not status["enabled"] and not status["moving"], status
    pico.ok("dry off")
    assert pico.send("join begin")["type"] == "error", "must be refused while disabled"
    for bad in ("j 10 1000", "join end", "join", "join x", "j"):
        assert pico.send(bad)["type"] == "error", bad
    pico.ok("dry on")
    pico.ok("zero")
    position = 0
    rng = random.Random(1)

    def check(f, moves, *results):
        nonlocal position
        assert f["result"] in results, f
        position += walk(moves, f["emitted_steps"])
        assert f["position"] == position and f["late_steps"] == 0, (f, position)
        assert f["cores"] == args.cores, f
        if f["result"] != "aborted":
            assert f["emitted_steps"] == f["planned_steps"], f
            if f["segments"] == 1:
                assert -100 <= f["elapsed_us"] - f["planned_us"] <= 2500, f
        now = pico.ok("status")
        assert not now["moving"] and not now["joined"] and now["position"] == position, now

    def run(moves, **settings):
        pico.settings(**settings)
        pico.begin()
        assert pico.add(moves) == len(moves), pico.finished
        pico.ok("join end")
        f = pico.result()
        check(f, moves, "complete")
        assert f["emitted_steps"] == sum(abs(s) for s, _ in moves), f
        return f

    # Bad moves are refused, and none of that line is added.
    pico.settings()
    pico.begin()
    for bad in ("j 0 1000", "j 10", "j 10 0", "j 10 150001", "j 5 100 x 100", "j 5 100 0 100",
                "j 16000001 1000", "j " + "1 100 " * 17, "move 10", "join begin", "disable",
                "enable", "dry off", "zero"):
        assert pico.send(bad)["type"] == "error", bad
    assert pico.ok("status")["free_moves"] == 256
    pico.ok("join end")
    assert pico.send("j 10 1000")["type"] == "error" or pico.finished, "must be refused after end"
    check(pico.result(), [], "complete")
    print("Bad commands refused")

    # Short lines must take the same time as one move. At this speed, braking needs
    # 1,000 steps, or 125 moves of 8. That leaves plenty of the 256-move window spare.
    times = {}
    for length in (40000, 400, 80, 16, 8):
        f = run([(length, 10000)] * (40000 // length), accel=50000)
        times[length] = f["planned_us"]
        print(f"40,000 steps in moves of {length:5}: {f['planned_us'] / 1e6:.4f} s, "
              f"{f['planned_packets']} packets, {f['segments']} segment(s)")
        assert f["segments"] == 1, f
    assert max(times.values()) - min(times.values()) < 100, times
    # At 20,000/s, braking needs 250 of these moves. If USB is at all late, it can't
    # quite reach full speed, but it must still be smooth.
    f = run([(16, 20000)] * 2500, accel=50000)
    print(f"The same at 20,000/s, in moves of 16: {f['planned_us'] / 1e6:.4f} s "
          "(2.3955 s as one move)")
    assert f["segments"] == 1 and f["planned_us"] < 2395527 * 1.05, f

    # Reversals, and settings from gentle to the fastest allowed.
    for i, (speed, accel, limit_us, queue_us) in enumerate((
            (2000, 8000, 10, 20000), (20000, 50000, 1, 100000), (50000, 200000, 5, 5000),
            (150000, 2000000, 10, 20000), (150000, 2000000, 1, 100000))):
        moves = [(rng.choice((-1, 1)) * rng.randint(1, speed // 20), rng.uniform(speed / 4, speed))
                 for _ in range(200)]
        f = run(moves, accel=accel, limit_us=limit_us, queue_us=queue_us)
        print(f"200 random moves, up to {speed}/s, {accel}/s^2, {limit_us} us: "
              f"{f['planned_us'] / 1e6:.3f} s, {f['planned_packets']} packets, "
              f"{f['segments']} segment(s)")
    f = run([(1000, 5000), (-1000, 5000)] * 20, accel=200000)
    assert f["position"] == position

    # More moves than fit in the queue, sent as it runs.
    f = run([(40, 20000)] * 2500, accel=50000)
    print(f"2,500 short moves sent live: {f['planned_us'] / 1e6:.3f} s, {f['segments']} segment(s)")

    # Moves stop arriving. It must stop smoothly, wait, then carry on.
    pico.settings(accel=50000)
    pico.begin()
    first, second = [(100, 10000)] * 60, [(-100, 10000)] * 60
    pico.add(first)
    deadline = time.monotonic() + 5
    while True:
        s = pico.ok("status")
        if s["emitted_steps"] == 6000 and s["planned_speed"] == 0:
            break
        assert time.monotonic() < deadline, s
        time.sleep(0.01)
    for _ in range(10):
        s = pico.ok("status")
        assert s["moving"] and s["joined"] and s["emitted_steps"] == 6000, s
        time.sleep(0.05)
    pico.add(second)
    pico.ok("join end")
    f = pico.result()
    check(f, first + second, "complete")
    assert f["segments"] == 2 and f["emitted_steps"] == 12000, f
    print("Waited for more moves, then carried on")

    # Single moves straight after joined ones must go the right way.
    for joined_dir in (1, -1):
        for single_dir in (1, -1):
            for a2 in (0, 1):
                run([(joined_dir * 100, 5000)], accel=50000)
                assert pico.ok("status")["dir_pin"] == (joined_dir > 0)
                pico.settings(a2=a2)
                pico.ok(f"move {single_dir * 300}")
                assert pico.ok("status")["dir_pin"] == (single_dir > 0), "DIR is wrong"
                f = pico.result()
                position += single_dir * 300
                assert f["result"] == "complete" and f["position"] == position, f
                assert pico.ok("status")["dir_pin"] == (single_dir > 0)
    print("DIR pin correct for single moves after joined ones")
    assert pico.ok("status")["cores"] == 1, "single moves must use one core"

    # Stop and Abort at random times. The moves give the right position independently.
    for action, count in (("stop", 120), ("abort", 40)):
        results = {}
        for i in range(count):
            speed, accel = ((2000, 8000), (20000, 50000), (50000, 200000),
                            (150000, 2000000))[i % 4]
            turns = (0, 0.1, 0.5)[i % 3]
            direction, moves = 1, []
            for _ in range(250):
                if rng.random() < turns:
                    direction = -direction
                moves.append((direction * rng.randint(1, speed // 40), rng.uniform(speed / 4, speed)))
            pico.settings(accel=accel, limit_us=(1, 10, 25)[i // 2 % 3],
                          queue_us=(5000, 20000, 100000)[i // 4 % 3])
            pico.begin()
            pico.add(moves)
            if i % 2:
                pico.ok("join end")
            time.sleep(rng.uniform(0, 0.6))
            pico.ok(action)
            f = pico.result()
            check(f, moves, "complete", "stopped" if action == "stop" else "aborted")
            results[f["result"]] = results.get(f["result"], 0) + 1
            if action == "abort" and f["result"] == "aborted":
                time.sleep(0.03)
                assert pico.ok("status")["position"] == position, "pulses continued after abort"
        print(f"{count} x {action}: {results}")
        assert results.get("stopped" if action == "stop" else "aborted", 0) > count / 2, results

    # No commands for a second: stop smoothly, with the position still known.
    for waiting in (False, True):
        pico.ok("zero")
        position = 0
        pico.settings(accel=50000)
        # The single move runs after 0.1 s, even without "join end".
        moves = [(20, 5000)] if waiting else [(100000, 5000)] * 2
        pico.begin()
        pico.add(moves)
        if not waiting:
            pico.ok("join end")
        started = time.monotonic()
        f = pico.wait_for("finished", timeout=5)
        took = time.monotonic() - started
        check(f, moves, "host_timeout")
        assert f["position_certain"] and 0.9 < took < 1.6, (took, f)
        assert not waiting or f["emitted_steps"] == 20, f
        print(f"No commands{' while waiting for moves' if waiting else ''}: "
              f"stopped after {took:.2f} s, {f['emitted_steps']} steps")

    pico.settings()
    pico.ok("set cores 1")
    pico.ok("dry off")
    assert not pico.ok("status")["enabled"]
    print(f"ALL PASSED on {args.cores} core(s). Driver was never enabled.")


if __name__ == "__main__":
    main()
