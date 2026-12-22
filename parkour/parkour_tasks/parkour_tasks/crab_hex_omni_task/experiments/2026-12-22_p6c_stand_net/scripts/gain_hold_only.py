#!/usr/bin/env python3
"""The gain test's second reading of "no robot may swing over 5 deg in the 15 s hold": the swing inside the hold alone.

P6b's swing (``check_rise.rocking``, what the rule was applied with) starts 2.5 s after lift-off, so it includes the climb.
This runs ``check_rise.py``'s rise with a 15 s hold and also takes the largest 4 s pitch window that lies wholly inside
the hold, and the pitch's whole range over it.

  gain_hold_only.py --out DIR KP SEED      (under Isaac's python; writes DIR/hold_only.json)
"""
import importlib.util
import json
import os
import sys
from pathlib import Path

import numpy as np

SC = Path(__file__).resolve().parents[2] / "2026-12-18_p6a2_servos_check/scripts/check_rise.py"
HOLD_S = 15.0
_i = sys.argv.index("--out")
OUT = Path(sys.argv[_i + 1])
KP, SEED = [a for a in sys.argv[1:_i] + sys.argv[_i + 2:] if a != "--headless"]
sys.argv = [str(SC), "--out", str(OUT), "--headless", "--servo", "priv", "--slop", "--repeats", "4", "--seed", SEED,
            "--kp", KP, "--hold-s", str(HOLD_S)]
_spec = importlib.util.spec_from_file_location("check_rise", SC)
CR = importlib.util.module_from_spec(_spec)
sys.modules["check_rise"] = CR
_spec.loader.exec_module(CR)
p6b_rocking = CR.rocking


def rocking(roll, pitch, gap, lift_s, end_s):
    first, last = (int(np.ceil(x / CR.TRACE_S - 1e-6)) for x in (end_s - HOLD_S, end_s - 0.05))
    p, w = pitch[first:last], round(4.0 / CR.TRACE_S)
    return {**p6b_rocking(roll, pitch, gap, lift_s, end_s),
            "hold_only_swing_deg": float(max(np.ptp(p[q:q + w]) for q in range(len(p) - w + 1))),
            "hold_only_range_deg": float(np.ptp(p))}


CR.rocking = rocking
drive, cfg = CR.scoring_driver()
rows = [e for e in CR.rise(int(SEED), drive, hold_s=HOLD_S)["rows"] if e["rocking"]]
out = {"kp": cfg["kp_per_s"], "rods": cfg["rods"], "seed": int(SEED), "hold_s": HOLD_S, "lifted": len(rows)}
for key in ("swing_deg", "hold_only_swing_deg", "hold_only_range_deg"):
    out[key] = {"largest": max(e["rocking"][key] for e in rows),
                "over_5deg": [[e["env"], e["kind"], e["rocking"][key]] for e in rows if e["rocking"][key] > 5.0]}
out["over_5deg_by_p6b"] = [{"env": e["env"], "kind": e["kind"], "band": e["band"], "end": e["end"], **e["rocking"]}
                           for e in rows if e["rocking"]["swing_deg"] > 5.0]
(OUT / "hold_only.json").write_text(json.dumps(out, indent=1) + "\n")
print("HOLDONLY", json.dumps(out), flush=True)
os._exit(0)
