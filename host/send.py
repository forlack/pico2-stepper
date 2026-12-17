#!/usr/bin/env python3
"""Streams a G-code file to the motion controller over Motion Protocol v1 (C1 Binary Cartesian
frames over WebSocket ws://motion.local/ws or USB /dev/ttyUSB0).

  python3 host/send.py FILE [--port ws://motion.local/ws | /dev/ttyUSB0] [--dry]

While running: Ctrl-C pauses (feed hold); Enter resumes, or Ctrl-C again stops and lifts the pen."""
import argparse
import signal
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import motion_link as ml


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("file", type=Path)
    ap.add_argument("--port", default="ws://motion.local/ws",
                    help="ws://motion.local/ws or /dev/ttyUSB0 (default: ws://motion.local/ws)")
    ap.add_argument("--dry", action="store_true", help="dry run (motors off, pen stays up)")
    args = ap.parse_args()

    text = args.file.read_text()
    ops = ml.gcode_to_c1_ops(text)
    print(f"Compiled {args.file.name}: {len(ops)} C1 ops ({len(ops) * 16:,} B)")

    link = ml.MotionLink(args.port)
    print(f"Connected: {link.hello}")
    try:
        if args.dry:
            link.command("dry on")
        else:
            st = link.status()
            if not st.get("enabled"):
                res = link.command("enable")
                if res.get("type") == "error":
                    sys.exit(f"enable failed: {res['message']}")

        held = False

        def on_sigint(_sig, _frame):
            nonlocal held
            if not held:
                held = True
                print("\nFeed hold! Press Enter to resume, or Ctrl-C again to stop.")
                link.command("hold")
            else:
                print("\nStopping...")
                link.cancel_now()
                sys.exit(130)

        signal.signal(signal.SIGINT, on_sigint)
        t0 = time.monotonic()

        def progress(done_ops, total_ops, seq, total_batches):
            pct = 100.0 * done_ops / max(1, total_ops)
            print(f"\r  batch {seq}/{total_batches} ({done_ops}/{total_ops} ops, {pct:5.1f}%)", end="", flush=True)

        done, wire_b = link.stream_c1(ops, on_progress=progress)
        dt = time.monotonic() - t0
        st = link.status()
        print(f"\nResult: {done['result']} in {dt:.2f} s ({wire_b:,} B on wire), xy={st.get('xy')}")
        if args.dry:
            link.command("dry off")
        return 0 if done.get("result") == "complete" else 1
    finally:
        link.close()


if __name__ == "__main__":
    sys.exit(main())
