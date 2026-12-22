#!/usr/bin/env python3
"""P6b PR 4: G1's verdict at other ensemble seeds, a check on the verdict's sampling (not a re-draw of the bands, and
not a choice of seed: the verdict is seed 4242's). Run after the verdict.

1. The final bands (this checkout's ``duty_actuator.py``) at five more seeds: the rows outside, the known exception, and
   the judged rows within 3 points of an edge.
2. At seeds 1-40, how often each judged row lands outside; then the row nearest an edge at the verdict seed, the YH8's
   Y12b + pulse reading, in one draw of 20,000 robots.

CPU only (about half an hour); reads files.

  python g1_seeds.py > ../results/g1/g1_other_seeds.txt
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
MANY = range(1, 41)
#: The judged row nearest an edge at the verdict seed (pct 93.0): its entry, item and statistic.
NEAREST = ("p3a_s1_commission_yh8_y12b", "pulse 1 (+0.30, 0.40 s)", "mean current reading")


def _tool():
    spec = importlib.util.spec_from_file_location("duty_replay__g1_seeds", TOOL)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod


def main():
    argparse.ArgumentParser(description=__doc__.splitlines()[0]).parse_args()
    dr = _tool()
    inp = json.loads(INPUTS.read_text())
    done = {}

    def rows_at(seed):
        if seed not in done:
            done[seed] = dr.g1(inp, {"final": str(dr.DUTY_PY)}, seed=seed)["final"]
        return done[seed]

    print("1. G1 at other ensemble seeds, final bands, 256 robots each: rows outside, the known exception, and judged "
          "rows within 3 points of an edge")
    for seed in SEEDS:
        print(f"seed {seed}: {dr.g1_summary(rows_at(seed))}")
        for r in rows_at(seed):
            where = "inside" if r["inside"] else "outside"
            tag = f"known exception ({where})" if r["exception"] else \
                (None if r["inside"] else "shown, outside") if r["not_judged"] else \
                "OUTSIDE" if not r["pass"] else "edge" if not 8 <= r["percentile"] <= 92 else None
            if tag:
                print(f"  {tag}: {r['log']} {r['item']} {r['statistic']}: log {r['log_value']:g}, p5/p50/p95 "
                      f"{r['p5']:g}/{r['p50']:g}/{r['p95']:g}, pct {r['percentile']:g}")

    print(f"\n2. The judged rows at seeds {MANY[0]}-{MANY[-1]}, 256 robots each: every one that ever lands outside")
    by_row = zip(*(rows_at(seed) for seed in MANY))
    judged = [rs for rs in by_row if not rs[0]["not_judged"] and not rs[0]["exception"]]
    out = [(sum(not r["inside"] for r in rs), rs) for rs in judged]
    for n, rs in sorted((x for x in out if x[0]), key=lambda x: -x[0]):
        pcts = [r["percentile"] for r in rs]
        print(f"  {n} of {len(rs)}: {rs[0]['log']} {rs[0]['item']} {rs[0]['statistic']}: log {rs[0]['log_value']:g}, "
              f"pct {min(pcts):g}-{max(pcts):g}, seeds {[s for s, r in zip(MANY, rs) if not r['inside']]}")
    print(f"  the other {sum(not n for n, _ in out)} of {len(judged)} never do (the exception apart)")
    clean = sum(all(rs[k]["inside"] for rs in judged) for k in range(len(MANY)))
    print(f"  all {len(judged)} inside at {clean} of {len(MANY)} seeds")
    da = dr._load("duty_actuator__g1_seeds", dr.DUTY_PY)
    entry = next(e for e in inp["entries"] if e["name"] == NEAREST[0])
    for n, seed in ((dr.G1_ROBOTS, dr.G1_SEED), (20000, dr.G1_SEED)):
        r = next(r for r in dr.g1_entry(da, entry, n, seed) if (r["log"], r["item"], r["statistic"]) == NEAREST)
        print(f"  {' '.join(NEAREST)}, {n} robots at seed {seed}: {'inside' if r['inside'] else 'OUTSIDE'}, log "
              f"{r['log_value']:g} mA, p95 {r['p95']:g}, pct {r['percentile']:g}")


if __name__ == "__main__":
    main()
