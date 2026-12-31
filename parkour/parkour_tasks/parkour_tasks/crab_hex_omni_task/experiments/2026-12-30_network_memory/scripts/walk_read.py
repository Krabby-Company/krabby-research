#!/usr/bin/env python3
"""Step 4's result from ``walk_scan.py``'s runs, by the plan's rule:  walk_read.py RUNS_DIR OUT.json

A walk succeeds when it finishes its schedule and crosses the terrain. ``worth``: success with the true scan less success with
the flat one, over four seeds of 100 walks; its lower bound treats the two sets of walks as independent."""
import json
import math
import sys
from pathlib import Path

WORTH, LOWER, TOO_HARD, FLAT_WITHIN, SEEDS, WALKS = 0.15, 0.07, 0.25, 0.05, (1, 2, 3, 4), 400
BODY_KG = {"record": 87.997, "rough": 158.757}                      # the body each teacher was trained on
runs, out, rows, flat = Path(sys.argv[1]), Path(sys.argv[2]), {}, {}
for teacher in ("record", "rough"):
    for terrain in ("flat", "ledge_down", "slopes", "pits"):
        rate, seeds, change = {}, {}, {}
        for scan in ("true", "flat"):
            got = [json.loads((runs / f"{teacher}_{terrain}_{scan}_{s}/result.json").read_text()) for s in SEEDS]
            for s, g in zip(SEEDS, got):
                assert (g["teacher"], g["terrain"], g["scan"], g["seed"]) == (teacher, terrain, scan, s), g["stamp"]
                assert (g["swapped_ticks"] > 0) == (scan == "flat"), g["stamp"]
                kg = json.loads((Path(g["stamp"]) / "run_meta.json").read_text())["body_masses_kg"][0]
                assert abs(kg - BODY_KG[teacher]) < 0.01, (g["stamp"], kg)
            ok = [[a and b for a, b in zip(g["finished"], g["crossed"])] for g in got]
            assert sum(map(len, ok)) == WALKS, (teacher, terrain, scan, [len(k) for k in ok])
            rate[scan], seeds[scan] = sum(map(sum, ok)) / WALKS, [round(sum(k) / len(k), 3) for k in ok]
            change[scan] = round(max(g["mean_change"] for g in got), 4)
        worth = rate["true"] - rate["flat"]
        se = math.sqrt(sum(p * (1 - p) / WALKS for p in rate.values()))
        row = {"true": round(rate["true"], 3), "flat": round(rate["flat"], 3), "worth": round(worth, 3), "lower_95": round(worth - 1.96 * se, 3),
               "upper_95": round(worth + 1.96 * se, 3), "seeds": seeds, "largest_mean_change": change["flat"]}
        if terrain == "flat":
            flat[teacher] = {**row, "ok": abs(worth) <= FLAT_WITHIN}
        else:
            row["result"] = ("too hard to say" if rate["true"] < TOO_HARD else
                             "counts" if worth >= WORTH and worth - 1.96 * se > LOWER else "does not count")
            rows[f"{teacher}/{terrain}"] = row
valid = all(f["ok"] for f in flat.values())
counts = [k for k, r in rows.items() if r["result"] == "counts"] if valid else []
res = {"flat_ground": flat, "swap_ok": valid, "rows": rows, "counts": counts, "step_5_runs": bool(counts)}
out.write_text(json.dumps(res, indent=1) + "\n")
for k, r in {**{f"{t}/flat ground": f for t, f in flat.items()}, **rows}.items():
    print(f"{k:20s} true {r['true']:.3f} flat {r['flat']:.3f} worth {r['worth']:+.3f} [{r['lower_95']:+.3f}, {r['upper_95']:+.3f}]", r.get("result", r.get("ok")))
print("swap ok:", valid, "| counts:", counts or "nothing", "| step 5 runs:", bool(counts))
