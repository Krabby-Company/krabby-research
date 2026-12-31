#!/usr/bin/env python3
"""Checks step 4's setup: does a true-scan walk end as it did in November?  walk_november.py RUNS_DIR NOVEMBER_DIR OUT.json

Every November run with the same teacher file, body weight, terrain and seed, walk by walk (finished and crossed).
NOVEMBER_DIR is the main checkout's ``parkour/outputs/omni_plan``, which git ignores."""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "2026-11-10_rough_terrain/scripts"))
import readout

runs, november, out, res = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3]), []
meta = lambda p: json.loads((p / "run_meta.json").read_text())
for f in sorted(runs.glob("*_true_[1-4]/result.json")):
    r = json.loads(f.read_text())
    if r["terrain"] == "flat":
        continue
    now, mine = [a and b for a, b in zip(r["finished"], r["crossed"])], meta(Path(r["stamp"]))
    row = f"rt_{r['terrain']}_b2__omni"
    for p in sorted(november.glob(f"**/{row}/seed{r['seed']:03d}/*/run_meta.json")):
        m = meta(p.parent)
        if m["checkpoint_sha256"] != mine["checkpoint_sha256"] or abs(m["body_masses_kg"][0] - mine["body_masses_kg"][0]) > 0.01:
            continue
        try:
            t = readout.episode_table(p.parent, r["cross_m"])
        except FileNotFoundError:                                       # its raw walks were deleted since
            continue
        then = [bool(t["completion"][i]) and bool(t["crossed"][i]) for i in sorted(t["completion"])]
        res.append({"teacher": r["teacher"], "terrain": r["terrain"], "seed": r["seed"], "november": str(p.parent.relative_to(november)),
                    "walks": len(then), "succeeded_then": sum(then), "succeeds_now": sum(now), "same_outcome": sum(a == b for a, b in zip(then, now))})
out.write_text(json.dumps(res, indent=1) + "\n")
for x in res:
    print(x)
