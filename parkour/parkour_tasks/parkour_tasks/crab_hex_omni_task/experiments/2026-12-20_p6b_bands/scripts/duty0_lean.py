"""P6b PR 2: how far each lifted robot leans once duty goes to 0, from ``check_rise.py``'s ``trace.npz``. The gates don't
score it (G4 counts a tilt past 15 deg or a dropped corner). The trace has to hold every robot: check_rise.py keeps the
corner envs and the first 32 random ones, so these runs came from a copy with its ``sel`` widened to all.

  python duty0_lean.py OUT.json NAME=RUN_DIR ...

Per random robot that lifted: its legs' mean stiffness (kN/m) and mean knee / hip ratio, tilt over the powered hold's last second and at the end of
the run (deg), the lean's rate over the last second (deg/s), and how unevenly its hip rods crept at duty 0 (mm, the
furthest rod's move less the least's). Also the robots that rock under power: pitch swinging over 5 deg peak to peak within
some 4 s, from 2 s after lift-off to the end of the powered hold.
"""
import json
import math
import sys

import numpy as np


def run(d):
    z = np.load(f"{d}/trace.npz")
    rows = json.load(open(f"{d}/check.json"))["rows"]
    t, tilt, duty = z["t"], np.degrees(np.hypot(z["roll"], z["pitch"])), np.abs(z["duty_h"]).max(axis=2)
    sec, out, rock, column = int(round(1 / (t[1] - t[0]))), [], [], {int(e): c for c, e in enumerate(z["env_ids"])}
    for r in rows:
        if r["kind"] != "random" or r["lift_off_s"] is None:
            continue
        e = column[r["env"]]
        j = min(int(np.flatnonzero(duty[:, e] > 0)[-1]) + 1, len(t) - 1)
        pitch = np.degrees(z["pitch"][int(np.searchsorted(t, r["lift_off_s"])) + 2 * sec:j, e])
        if any(np.ptp(pitch[k:k + 4 * sec]) > 5 for k in range(0, len(pitch) - 3 * sec, sec // 2)):
            rock.append(r["env"])
        crept = 1000 * (z["rod_h"][-1, e] - z["rod_h"][j, e])
        kv, ratio = (math.exp(np.mean(np.log(r["slop"][k]))) for k in ("kv", "ratio")) if r.get("slop") else (None, None)
        out.append([r["env"], kv and round(kv / 1000, 2), ratio and round(ratio, 3), round(float(t[-1] - t[j]), 1), round(float(np.median(tilt[j - sec:j, e])), 2),
                    round(float(tilt[-1, e]), 2), round(float(tilt[-1, e] - tilt[-1 - sec, e]), 3), round(float(crept.max() - crept.min()), 1)])
    a = np.array([x[4:] for x in out])
    lean = a[:, 1] - a[:, 0]
    by = {}
    for col, cuts in (("kv_kn_per_m", (2.3, 4, 6, 9, 25.01)), ("ratio", (0.333, 0.6, 1, 1.7, 3.01))):
        x = np.array([r[1 + (col == "ratio")] or 0 for r in out], dtype=float)
        by[col] = {f"{lo:g}-{hi:.3g}": [int((lean[m] > 4).sum()), int(m.sum())]
                   for lo, hi in zip(cuts, cuts[1:]) if (m := (x >= lo - 1e-3 * (lo == cuts[0])) & (x < hi)).any()}
    return {"lifted": len(out), "rock_over_5_deg_under_power": rock, "duty0_s_min_p50_max": np.percentile([x[3] for x in out], [0, 50, 100]).round(1).tolist(), "hold_tilt_deg_p50_p95": np.percentile(a[:, 0], [50, 95]).round(1).tolist(), "lean_deg_p50_p95_max": np.percentile(lean, [50, 95, 100]).round(1).tolist(),
            "end_tilt_over_4_deg": int((a[:, 1] > 4).sum()), "lean_over_2_deg": int((lean > 2).sum()), "lean_over_4_deg": int((lean > 4).sum()),
            "still_leaning_over_0p3_deg_s": int((a[:, 2] > 0.3).sum()),
            "uneven_creep_mm_median_lean_over_4_and_under_1": [round(float(np.median(a[m, 3])), 1) if m.any() else None for m in (lean > 4, lean < 1)],
            "lean_over_4_deg_by": by,
            "columns": ["env", "kv_kn_per_m", "ratio", "duty0_s", "hold_tilt_deg", "end_tilt_deg", "last_1s_deg_s", "uneven_creep_mm"], "robots": out}


def main():
    out = {k: run(d) for k, d in (a.split("=", 1) for a in sys.argv[2:])}
    open(sys.argv[1], "w").write(json.dumps(out, separators=(",", ":")))
    for k, r in out.items():
        print(k, {a: b for a, b in r.items() if a not in ("robots", "columns")})


if __name__ == "__main__":
    main()
