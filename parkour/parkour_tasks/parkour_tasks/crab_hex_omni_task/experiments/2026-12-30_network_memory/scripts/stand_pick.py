#!/usr/bin/env python3
"""Step 3's result from ``stand_fit.py``'s per-robot errors, by the plan's rule:  stand_pick.py FITS.pt OUT.json

Every share is over the same robots: those scored both at 12-15 s and at 57-60 s. The yardstick is today's memory without a
camera at 15 s. A design passes if its worst camera case at 60 s is at most 2 points below that, on the mean of three seeds."""
import json
import sys

import torch

from memory_designs import DESIGNS

MARGIN, LEAK, BETTER, LEAST = 2.0, 4.0, 2.0, 1500
raw = {k: v.float() for k, v in torch.load(sys.argv[1]).items()}
same = torch.isfinite(raw["yardstick/0/test/none/15"]) & torch.isfinite(raw["short/0/test/lost/60"])
within = lambda name, seed, at: 100 * (raw[f"{name}/{seed}/test/{at}"][same].abs() <= 1).float()
mean = lambda name, at: torch.stack([within(name, s, at) for s in (0, 1, 2)]).mean(0)
yard, res = mean("yardstick", "none/15"), {}
for name in DESIGNS:
    if f"{name}/2/test/lost/60" not in raw:
        continue
    share = {c: mean(name, f"{c}/60") for c in ("expected", "double", "lost")}
    worst = min(share, key=lambda c: float(share[c].mean()))
    gap = share[worst] - yard
    res[name] = {**{c: round(float(v.mean()), 1) for c, v in share.items()}, "worst": worst, "against_yardstick": round(float(gap.mean()), 2),
                 "standard_error": round(float(gap.std() / len(gap) ** 0.5), 2), "passes": float(gap.mean()) >= -MARGIN,
                 "seeds": {s: {c: round(float(within(name, s, f"{c}/60").mean()), 1) for c in share} for s in (0, 1, 2)}}
leak = res["stand_today"]["lost"] - res["short"]["lost"]
passing = [n for n in res if res[n]["passes"]]
simplest = passing[0] if passing else None
better = [n for n in passing if res[n][res[n]["worst"]] >= res[simplest][res[simplest]["worst"]] + BETTER]
out = {"robots": int(same.sum()), "enough_robots": int(same.sum()) >= LEAST, "yardstick": round(float(yard.mean()), 1),
       "yardstick_seeds": [round(float(within("yardstick", s, "none/15").mean()), 1) for s in (0, 1, 2)],
       "leak_check": {"today_less_short_lost_60": round(leak, 1), "ok": leak <= LEAK}, "designs": res, "pass": passing,
       "simplest_that_passes": simplest, "clearly_better_than_it": better}
open(sys.argv[2], "w").write(json.dumps(out, indent=1) + "\n")
print(json.dumps({k: v for k, v in out.items() if k != "designs"}, indent=1))
for n, r in res.items():
    print(f"{n:13s}", {k: r[k] for k in ("expected", "double", "lost", "worst", "against_yardstick", "standard_error", "passes")})
