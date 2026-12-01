#!/usr/bin/env python3
"""Compares normal packing, A2 and joined moves: CPU use and Stop delay. Dry run, about
3 minutes."""
import sys
import time

from hardware_test import Pico, find_port

CLOCK = 150_000_000
MODES = [("normal 2 ms", dict(a2=0)), ("A2 2 us", dict(a2=1, limit_us=2)),
         ("A2 5 us", dict(a2=1, limit_us=5)), ("A2 10 us", dict(a2=1, limit_us=10)),
         ("A2 25 us", dict(a2=1, limit_us=25))]


def joined(pico, moves):
    pico.ok("join begin")
    free, i = 256, 0
    while i < len(moves):
        n = min(5, free, len(moves) - i)
        if n:
            reply = pico.ok("j " + " ".join(f"{s} {v}" for s, v in moves[i:i + n]))
            i += n
        else:
            time.sleep(0.002)
            reply = pico.ok("status")
        free = reply["free_moves"]
    pico.ok("join end")
    end = time.monotonic() + 30
    while time.monotonic() < end:
        status = pico.ok("status")  # also tells the Pico we're still here
        if not status["moving"]:
            # "finished" may have come before a reply and been skipped, but the
            # status has the same values.
            return status
        time.sleep(0.02)
    raise TimeoutError("joined moves did not finish")


def main():
    pico = Pico(sys.argv[1] if len(sys.argv) > 1 else find_port())
    status = pico.ok("status")
    assert not status["enabled"] and not status["moving"], status
    pico.ok("dry on")
    try:
        print("CPU: time inside motion code only. It leaves out interrupt entry/exit and the SDK timer.")
        for steps, speed, accel in ((25600, 6000, 8000), (100000, 50000, 100000),
                                    (300000, 150000, 2000000)):
            print(f"\n{steps} steps, {speed}/s, {accel}/s^2")
            print(f"{'':12} {'packets':>8} {'cycles/packet':>14} {'CPU':>7} {'longest refill':>15}")
            for name, mode in MODES:
                pico.settings(speed=speed, accel=accel, **mode)
                pico.ok(f"move {steps}")
                f = pico.wait_for("finished", timeout=20)
                assert f["result"] == "complete" and f["late_steps"] == 0, f
                pico.s.write(b"profile\n")
                p = pico.wait_for("profile")
                cpu = (p["tick"]["total"] + p["dma"]["total"]) / (f["elapsed_us"] * CLOCK / 1e6)
                print(f"{name:12} {f['planned_packets']:8} "
                      f"{p['plan']['total'] / p['plan']['count']:14.0f} {cpu:7.3%} "
                      f"{p['tick']['max'] / CLOCK * 1e6:12.0f} us")

        speed, accel, start = 20000, 50000, 80
        braking = (speed - start) / accel
        print(f"\nStop delay at {speed}/s: time from sending stop until braking starts")
        for queue_us in (5000, 20000):
            for name, mode in MODES:
                if name in ("A2 2 us", "A2 5 us"):
                    continue
                delays = []
                for i in range(8):
                    pico.settings(speed=speed, accel=accel, queue_us=queue_us, **mode)
                    pico.ok("move 1000000")
                    time.sleep(0.8 + 0.0037 * i)  # at full speed by then
                    sent = time.monotonic()
                    pico.ok("stop")
                    f = pico.wait_for("finished", timeout=5)
                    delays.append((time.monotonic() - sent - braking) * 1000)
                    assert f["result"] == "stopped", f
                print(f"queue {queue_us // 1000:2} ms, {name:12} average {sum(delays) / 8:5.0f} ms, "
                      f"longest {max(delays):5.0f} ms")

        print("\nJoined moves, 10 us limit: CPU (motion code only) for 40,000 steps at 10,000/s")
        for length in (40000, 80, 16, 8):
            pico.settings(accel=50000)
            f = joined(pico, [(length, 10000)] * (40000 // length))
            pico.s.write(b"profile\n")
            p = pico.wait_for("profile")
            cpu = (p["tick"]["total"] + p["dma"]["total"]) / (f["elapsed_us"] * CLOCK / 1e6)
            print(f"moves of {length:5}: {f['planned_packets']:4} packets, {cpu:6.3%}, longest "
                  f"refill {p['tick']['max'] / CLOCK * 1e6:.0f} us")
            assert f["result"] == "complete" and f["late_steps"] == 0, f

        # Joined moves brake to 0, not to the start speed.
        print(f"\nJoined moves: Stop delay at {speed}/s, measured the same way")
        for queue_us in (20000, 100000):
            for length in (1000000, 400):
                delays = []
                for i in range(8):
                    pico.settings(accel=accel, queue_us=queue_us)
                    pico.ok("join begin")
                    for _ in range(50 if length == 400 else 1):
                        pico.ok("j " + " ".join(f"{length} {speed}" for _ in range(5)))
                    pico.ok("join end")  # or a few long moves would never start
                    time.sleep(0.6 + 0.0037 * i)
                    sent = time.monotonic()
                    pico.ok("stop")
                    f = pico.wait_for("finished", timeout=5)
                    delays.append((time.monotonic() - sent - speed / accel) * 1000)
                    assert f["result"] == "stopped" and f["emitted_steps"] > 5000, f
                print(f"queue {queue_us // 1000:3} ms, moves of {length:7}: average "
                      f"{sum(delays) / 8:5.0f} ms, longest {max(delays):5.0f} ms")
    finally:
        pico.ok("abort")
        pico.settings()
        pico.ok("dry off")
    assert not pico.ok("status")["enabled"]


if __name__ == "__main__":
    main()
