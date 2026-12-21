"""P6b PR 2: how the load loop's softest corners go over, from ``slop_load_loop.py``'s traces (its ``trace.npz``).

  python soft_corner.py OUT.json NAME=RUN_DIR ...

Per run: how many robots toppled (ended tilted past 15 deg) in (a), the driven envs, and (b), the duty-0 hold; and over
the toppled ones, the read load's sign flips and alternations from 0.5 s until each robot's tilt passes 15 deg, i.e.
whether the law was chattering before it went over. Per full-duty (a) robot (runs of up to 8 corners), every 0.2 s: the body's height and tilt, each leg's knee angle and deflection (joint minus target), hip load and
hip rod speed, and the read load's sign flips and alternations (successive changes over 50 N with opposite signs, #45's
D1) in the 0.2 s before; and the tilt at the first flip after the drive starts.
"""
import json
import sys

import numpy as np


def run(d):
    z = np.load(f"{d}/trace.npz")
    cfg = json.load(open(f"{d}/load_loop.json"))
    S, dt, drive = int(z["S"]), float(z["dt"]), z["drive"]
    n = int(round(4.5 / dt))                                            # the drive's end; later runs hold on at duty 0
    F, V, tilt = z["f"][:n * S], z["speed"][:n * S], z["tilt"][:n]
    corners = [[r["kv"], round(r["ratio"], 3), r["lash_mm"]] for r in cfg["a"][::2]]
    flips = np.sign(F[1:]) * np.sign(F[:-1]) < 0
    df = np.diff(F, axis=0)
    alt = (df[1:] * df[:-1] < 0) & (np.abs(df[1:]) > 50) & (np.abs(df[:-1]) > 50)
    out = {"hip_law": cfg["hip_law"], "zeta": cfg["zeta"], "corners_kv_ratio_lash": corners, "toppled": [], "driven": []}
    for c, corner in enumerate(corners):
        here = z["corner"] == c
        n = {k: [int((tilt[-1, m] > 15).sum()), int(m.sum())] for k, m in (
            ("a_duty_1", here & (drive == 1)), ("a_duty_0p4", here & (drive > 0) & (drive < 1)), ("b_duty_0", here & (drive == 0)))}
        out["toppled"].append({"corner": corner, **n})
    on, n_step, down = int(round(1.5 / dt)), int(round(0.2 / dt)), int(round(0.5 / dt))
    over = [(e, int(np.argmax(tilt[:, e] > 15))) for e in np.flatnonzero(tilt[-1] > 15)]
    out["before_15_deg"] = {"toppled": len(over), "of": len(corners) * 16} | {
        k: int(sum(x[down * S:max(i, down) * S, e].sum() for e, i in over)) for k, x in (("sign_flips", flips), ("alternations", alt))} | {
        "hip_substeps": int(sum(6 * S * max(i - down, 0) for _, i in over))}
    for e in np.flatnonzero(drive == 1) if len(corners) <= 8 else ():
        first = np.flatnonzero(flips[on * S:, e].any(axis=1))
        rows = []
        for i in range(on - 1, len(tilt), n_step):
            w = slice(max(i + 1 - n_step, 0) * S, (i + 1) * S)
            rows.append({"t_s": round((i + 1) * dt, 2), "z_mm": round(1000 * float(z["z"][i, e])), "tilt_deg": round(float(tilt[i, e]), 1),
                         "knee_deg": np.degrees(z["tk"][i, e]).round(0).astype(int).tolist(),
                         "knee_deflection_deg": np.degrees(z["tk"][i, e] - z["tk_t"][i, e]).round(0).astype(int).tolist(),
                         "hip_load_n": F[w, e].mean(axis=0).round(0).astype(int).tolist(),
                         "hip_rod_mm_s": (1000 * V[w, e].mean(axis=0)).round(0).astype(int).tolist(),
                         "sign_flips": int(flips[w, e].sum()), "alternations": int(alt[w, e].sum())})
        out["driven"].append({"corner": corners[int(z["corner"][e])], "duty": float(drive[e]), "toppled": bool(tilt[-1, e] > 15),
                              "tilt_at_first_sign_flip_deg": round(float(tilt[on + first[0] // S, e]), 1) if len(first) else None,
                              "trace": rows})
    return out


def main():
    out = {k: run(d) for k, d in (a.split("=", 1) for a in sys.argv[2:])}
    open(sys.argv[1], "w").write(json.dumps(out, separators=(",", ":")))
    for k, r in out.items():
        print(k, r["hip_law"], r["before_15_deg"], r["toppled"], [(x["corner"], x["toppled"], x["tilt_at_first_sign_flip_deg"]) for x in r["driven"]])


if __name__ == "__main__":
    main()
