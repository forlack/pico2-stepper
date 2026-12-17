#!/usr/bin/env python3
"""Compares joined moves on one and two cores: CPU, refills, Stop and live moves over
USB. Dry run, about 4 minutes. The driver stays disabled."""
import statistics
import sys
import time

from hardware_test import find_port
from joined_test import JoinedPico

CLOCK = 150_000_000


def stream(pico, moves, accel):
    """Send moves as fast as the Pico has room, without waiting for each reply. Returns
    the final message and how long status requests took to answer, in ms."""
    lines, i = [], 0
    while i < len(moves):
        line, count = "j", 0
        while i + count < len(moves) and count < 16:
            more = f"{line} {moves[i + count][0]} {moves[i + count][1]:g}"
            if len(more) > 90:
                break
            line, count = more, count + 1
        lines.append((line, count))
        i += count
    free = pico.ok(f"join begin {accel:g}")["free_moves"]
    pending, unanswered, at, latency, ended = [], 0, 0, [], False
    while not pico.finished:
        burst = []
        while at < len(lines) and lines[at][1] <= free - unanswered:
            burst.append(lines[at])
            unanswered += lines[at][1]
            at += 1
        text = "".join(line + "\n" for line, _count in burst)
        pending += [count for _line, count in burst]
        if at == len(lines) and not ended:
            text += "join end\n"
            pending.append(0)
            ended = True
        if not pending:  # no room, so ask again
            text += "status\n"
            pending.append(None)
        sent = time.perf_counter()
        pico.s.write(text.encode())
        while pending:
            count = pending.pop(0)
            reply = pico.wait_for("joined", "status", "error")
            assert reply["type"] == ("status" if count is None else "joined"), reply
            if count is None:
                latency.append((time.perf_counter() - sent) * 1000)
                if not reply["joined"] and pico.finished:
                    break
            else:
                unanswered -= count
            free = reply["free_moves"]
        if ended:
            time.sleep(0.005)
    return pico.finished.pop(0), latency


def main():
    pico = JoinedPico(sys.argv[1] if len(sys.argv) > 1 else find_port(), 1)
    status = pico.ok("status")
    assert not status["enabled"] and not status["moving"], status
    pico.ok("dry on")
    try:
        # name, steps per move, moves, speed, acceleration, limit, queue
        jobs = [("8 steps, 1,250 moves/s", 8, 2500, 10000, 50000, 10, 20000),
                ("16 steps, 3,125 moves/s", 16, 6000, 50000, 1000000, 10, 20000),
                ("8 steps, 6,250 moves/s", 8, 12000, 50000, 2000000, 10, 20000),
                ("5 steps, 10,000 moves/s", 5, 20000, 50000, 2000000, 10, 20000),
                ("4 steps, 25,000 moves/s", 4, 30000, 100000, 2000000, 10, 20000),
                ("reversals, 80 steps, 1 us limit", 0, 100, 20000, 200000, 1, 20000)]
        print("CPU is time inside motion code only, without USB or interrupt entry and exit.")
        print(f"{'job':32} {'cores':>5} {'moves/s':>8} {'of ideal':>8} {'parts':>5} {'core 0':>7} "
              f"{'core 1':>7} {'longest refill':>14} {'look-ahead':>10} {'waits':>5} "
              f"{'status reply ms':>15}  result")
        for name, steps, count, speed, accel, limit_us, queue_us in jobs:
            moves = [(steps, speed)] * count if steps else [(80, speed), (-80, speed)] * (count // 2)
            for cores in (1, 2):
                pico.cores = cores
                pico.settings(limit_us=limit_us, queue_us=queue_us)
                f, latency = stream(pico, moves, accel)
                pico.s.write(b"profile\n")
                p = pico.wait_for("profile")
                seconds = f["planned_us"] / 1e6
                share = lambda *names: sum(p[n]["total"] for n in names) / CLOCK / seconds
                refill = share("tick", "dma")
                core0, core1 = (refill, 0) if cores == 1 else (share("feed"), refill)
                ideal = (steps * count / speed + speed / accel - 1 / accel ** 0.5 if steps
                         else count * 2 * (80 / accel) ** 0.5)
                reply = (f"{statistics.median(latency):6.2f} /{max(latency):6.2f}" if latency
                         else "n/a")
                good = f["result"] == "complete" and not f["late_steps"] and f["cores"] == cores
                print(f"{name:32} {cores:5} {count / seconds:8,.0f} {seconds / ideal:7.3f}x "
                      f"{f['segments']:5} {core0:7.2%} {core1:7.2%} "
                      f"{p['tick']['max'] / 150:11.0f} us {p['feed']['max'] / 150:7.0f} us "
                      f"{p['waits']:5} {reply:>15}  {'PASS' if good else f['result']}", flush=True)

        print("\nHeavy jobs, 10 runs each. More than one part means it had to stop partway.")
        for name, steps, count, speed, accel, limit_us, queue_us in jobs[1:5]:
            for cores in (1, 2):
                pico.cores = cores
                pico.settings(limit_us=limit_us, queue_us=queue_us)
                parts, rates = [], []
                for _ in range(10):
                    f, _latency = stream(pico, [(steps, speed)] * count, accel)
                    assert f["result"] == "complete" and not f["late_steps"], f
                    parts.append(f["segments"])
                    rates.append(count / (f["planned_us"] / 1e6))
                print(f"{name:26} {cores} core(s): {statistics.mean(rates):7,.0f} moves/s "
                      f"({min(rates):,.0f} to {max(rates):,.0f}), in one part "
                      f"{parts.count(1)}/10 times, most parts {max(parts)}", flush=True)

        speed, accel = 20000, 50000
        print(f"\nStop delay at {speed}/s: time from sending stop until braking starts")
        for queue_us in (20000, 100000):
            for cores in (1, 2):
                pico.cores = cores
                delays = []
                for i in range(10):
                    pico.settings(accel=accel, queue_us=queue_us)
                    pico.begin()
                    pico.add([(400, speed)] * 250)
                    pico.ok("join end")
                    time.sleep(0.6 + 0.0037 * i)
                    sent = time.monotonic()
                    pico.ok("stop")
                    while not pico.finished:
                        pico.ok("status")
                    f = pico.finished.pop(0)
                    delays.append((time.monotonic() - sent - speed / accel) * 1000)
                    assert f["result"] == "stopped" and f["emitted_steps"] > 5000, f
                print(f"queue {queue_us // 1000:3} ms, {cores} core(s): average "
                      f"{statistics.mean(delays):5.1f} ms, longest {max(delays):5.1f} ms", flush=True)
    finally:
        pico.ok("abort")
        pico.cores = 1
        pico.settings()
        pico.ok("dry off")
    assert not pico.ok("status")["enabled"]


if __name__ == "__main__":
    main()
