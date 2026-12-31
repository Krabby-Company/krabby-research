#!/usr/bin/env python3
"""What step 3 reports beside its result, deciding nothing:  stand_beside.py RUNS_DIR OUT.json

From ``stand_fit.py``'s per-robot errors with both cameras lost, on the same robots and with the same truth it scores
(the mean height error over a window's questions, one a second): the share within 1 inch, by kind of robot; the same
for two guesses that use no memory; and the share on the robots that really are more than 1 inch off."""
import json
import sys
from pathlib import Path

import torch

from memory_designs import DESIGNS

runs, out = Path(sys.argv[1]), Path(sys.argv[2])
raw = {k: v.float() for k, v in torch.load(runs / "fits/stand.pt").items()}
pct = lambda on: round(100 * float(on.float().mean()), 1)
RECS = {"test": ("v9005", "v9006", "v9007"), "net9009": ("net9009",), "set9010": ("set9010",)}
ROWS = {"varied robots, 60 s": ("test", 60, None), "network driving, 110 s": ("net9009", 110, None),
        "set-point robots, 60 s": ("set9010", 60, False), "varied robots in the set-point recording, 60 s": ("set9010", 60, True)}
res = {}
for label, (name, at, varied) in ROWS.items():
    true, lift, kinds = [], [], []
    for p in RECS[name]:
        r = torch.load(runs / f"stand/{p}/rec.pt", map_location="cpu", weights_only=False)
        good = (r["lift"] >= 0) & (r["stop"] < 0) & ~r["fell"]
        err, top, n = r["err_in"][good].float().clamp(-5, 5), r["top"][good].long(), torch.arange(int(good.sum()))
        q = r["first_q"][good].long()[:, None] + 10 * torch.arange(400)[None]
        inside = (q - top[:, None] > (at - 3) * 10) & (q - top[:, None] <= at * 10) & (q < err.shape[1])
        true.append((err.gather(1, q.clamp_max(err.shape[1] - 1)) * inside).sum(1) / inside.sum(1).clamp_min(1))
        lift.append(err[n, r["lift"][good].long()])
        kinds += [k == "random" for k, g in zip(r["kind"], good.tolist()) if g]
    true, lift, kinds = torch.cat(true), torch.cat(lift), torch.tensor(kinds)
    ok = torch.isfinite(raw[f"short/0/{name}/lost/{at}"]) & (torch.ones_like(kinds) if varied is None else kinds == varied)
    off = ok & (true.abs() > 1)
    res[label] = {"robots": int(ok.sum()), "more than 1 in off": int(off.sum()), "guess: no error": pct(true[ok].abs() <= 1),
                  "guess: the error at lift-off": pct((true - lift)[ok].abs() <= 1), "designs": {}}
    for d in DESIGNS:
        e = torch.stack([raw[f"{d}/{s}/{name}/lost/{at}"] for s in (0, 1, 2)])
        res[label]["designs"][d] = {"all": pct(e[:, ok].abs() <= 1), "on those more than 1 in off": pct(e[:, off].abs() <= 1)}
out.write_text(json.dumps(res, indent=1) + "\n")
print(json.dumps(res, indent=1))
