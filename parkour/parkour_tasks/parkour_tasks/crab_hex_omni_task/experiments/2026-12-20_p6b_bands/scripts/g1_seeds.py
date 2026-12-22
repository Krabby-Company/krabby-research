#!/usr/bin/env python3
"""P6b PR 4: G1's verdict at other ensemble seeds, a check on the verdict's sampling (not a re-draw of the bands).

Part 1, every row on the final bands (this checkout's ``duty_actuator.py``) at five more seeds: the rows outside, and
the rows within 3 points of an edge. Part 2, the yaw's six rows at ten seeds, on the final bands (``i_idle`` low end
0.10 A) and on main's at ``351fa8e2`` (0.15 A; ``--before``, a copy made by ``git show``; the two files differ only
there). CPU only; reads files.

  python g1_seeds.py --before <351fa8e2's duty_actuator.py> > ../results/g1/g1_other_seeds.txt
"""
from __future__ import annotations

import argparse
import importlib.util
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
TOOL = HERE.parents[1] / "tools" / "duty_replay.py"
INPUTS = HERE.parent / "results" / "g1" / "g1_inputs.json"
SEEDS = (4243, 4244, 1, 2, 3)
YAW_SEEDS = (4242, 4243, 4244, 1, 2, 3, 4, 5, 6, 7)


def _tool():
    spec = importlib.util.spec_from_file_location("duty_replay__g1_seeds", TOOL)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--before", required=True, help="main's duty_actuator.py at 351fa8e2 (the yaw's 0.15 A)")
    a = ap.parse_args()
    dr = _tool()
    inp = json.loads(INPUTS.read_text())
    print("Part 1: G1 at other ensemble seeds, final bands, 256 robots each; rows outside or within 3 points of an "
          "edge")
    for seed in SEEDS:
        rows = dr.g1(inp, {"final": str(dr.DUTY_PY)}, seed=seed)["final"]
        print(f"seed {seed}: {dr.g1_summary(rows)}")
        for r in rows:
            if not r["pass"] or r["percentile"] < 8 or r["percentile"] > 92:
                tag = "edge" if r["pass"] else ("known exception" if r.get("exception") else "OUTSIDE")
                print(f"  {tag}: {r['log']} {r['item']} {r['statistic']}: log {r['log_value']:g}, p5/p50/p95 "
                      f"{r['p5']:g}/{r['p50']:g}/{r['p95']:g}, pct {r['percentile']:g}")
    print("\nPart 2: the yaw's six rows at ten ensemble seeds (256 robots each): i_idle low end 0.15 A (main at "
          "351fa8e2) and 0.10 A (final)")
    yaw = {"entries": [e for e in inp["entries"] if e["motor"] == "z5d120"]}
    bands = {"low_end_0p15A": a.before, "low_end_0p10A": str(dr.DUTY_PY)}
    held = {lb: 0 for lb in bands}
    for seed in YAW_SEEDS:
        res = dr.g1(yaw, bands, seed=seed)
        cells = []
        for lb, rows in res.items():
            out = [r for r in rows if not r["pass"]]
            held[lb] += not out
            cells.append(f"{lb}: {dr.g1_summary(rows)}" + "".join(
                f" [{r['item']} {r['statistic']}: log {r['log_value']:g}, p5 {r['p5']:g}, pct {r['percentile']:g}]"
                for r in out))
        print(f"seed {seed}: " + "; ".join(cells))
    print("all six inside at: " + ", ".join(f"{lb} {n} of {len(YAW_SEEDS)} seeds" for lb, n in held.items()))


if __name__ == "__main__":
    main()
