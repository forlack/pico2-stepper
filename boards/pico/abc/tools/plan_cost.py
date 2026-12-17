"""Planning cost per move at 10 us for A, A2 and D. Needs the A/B/C firmware on the Pico.

Usage, from boards/pico/abc: python3 tools/plan_cost.py OUTPUT.json FILE.gcode
"""
import sys, json
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import bench_abc as b
p = b.Pico()
p.ask("setup 450 900 512 1 4096", "ok")
out = {}
for name, moves in b.workloads(Path(sys.argv[2])).items():
    p.load(moves)
    p.config(tolerance=10)
    total = max(len(moves), 300)
    row = {}
    for m in ("A", "A2", "D"):
        c = p.ask(f"plan {m} {total}", "plan", timeout=60)
        row["look"] = round(c["look_ahead"] / total)
        row[m] = round(c["with_packing"] / total)
    out[name] = row
    print(f"{name[:30]:30} look-ahead {row['look']:6,} | total with packing: A {row['A']:8,}  A2 {row['A2']:8,}  D {row['D']:8,}", flush=True)
json.dump(out, open(sys.argv[1], "w"))
