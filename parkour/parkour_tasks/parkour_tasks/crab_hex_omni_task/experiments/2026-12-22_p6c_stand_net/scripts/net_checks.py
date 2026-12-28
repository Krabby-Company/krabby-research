#!/usr/bin/env python3
"""P6c PR 3's measured-only list: the stand network, or the teacher, through ``check_rise.py``'s own rise with a longer
hold or a fault, and P6's extra checks taken every tick. None of it decides the pass; ``check_gates.bar`` does.

  net_checks.py --out DIR --seed N [--ckpt PATH] [--hold-s S] [--fault F] [--knee-set fr|all]      (under Isaac's python)

Without ``--ckpt`` the teacher drives, at its own settings (35/s, the true rods). ``--fault``, for every robot:
``current_0`` / ``current_half`` / ``current_double``: the boards' current readings times 0, 0.5 or 2 (the calibration's
stall reading, which the network's current is a share of, stays); ``missed_ticks``: missed ticks at the band's top chance;
``fr_drag_1.5`` / ``fr_drag_2.3``: the front right knee's motor held to 3.3 A, 1.5 or 2.3 A of it lost to drag, the
nearest to the robot's own on 12-27 (``2026-12-27_p6c_knee_range``). ``--knee-set``: ``check_rise.py``'s.

``DIR/checks.json``: the rise's rows, and per robot:

- **still**: over the hold from ``SETTLED_S`` after the ramp's end, the largest peak-to-peak of any true hip or knee rod
  (mm) and of the belly's height (in); ``height_err_in``, the height error (belly gap gained less commanded rise), each a
  1 s mean ending at ``HEIGHT_AT_S`` into the hold.
- **at_cap_s**: the longest unbroken time any joint's duty is at its cap, rise and hold (decision 9 stops at 1 s).
- **at_i_lim_s**, **at_i_lim_share**: the longest unbroken time any joint's motor runs at its current limit, rise and hold,
  and the share of the hold's joint-ticks there.
- **tilt**: the ZED's roll and pitch as the network reads them, their 1 s trailing median (sn3's G5 statistic): the largest
  from level after lift-off, and the largest change from the first second. Decision 9's limit isn't set; 4.0 deg is counted.
- **crouch**: all six hips' duties past their dead band in retraction at one tick of the first 2 s (sn3's G6).
"""
import argparse
import importlib.util
import json
import os
import sys
from pathlib import Path

EXP = Path(__file__).resolve().parents[1]
CHECK_RISE = EXP.parent / "2026-12-18_p6a2_servos_check/scripts/check_rise.py"
LABEL = ("--kp", "20", "--unwind-s", "4")          # train.py's: scoring refuses a network trained on another label
CURRENT = {"current_0": 0.0, "current_half": 0.5, "current_double": 2.0}
FR_I_LIM_A, FR_DRAG_A = 3.3, {"fr_drag_1.5": 1.5, "fr_drag_2.3": 2.3}
SETTLED_S, HEIGHT_AT_S, TILT_DEG, CROUCH_S = 2.0, (5, 10, 15, 20, 30, 40, 50, 60), 4.0, 2.0

ap = argparse.ArgumentParser()
ap.add_argument("--out", type=Path, required=True)
ap.add_argument("--seed", type=int, required=True)
ap.add_argument("--ckpt", type=Path, default=None)
ap.add_argument("--hold-s", type=float, default=5.0)
ap.add_argument("--fault", choices=(*CURRENT, "missed_ticks", *FR_DRAG_A), default=None)
ap.add_argument("--knee-set", choices=("fr", "all"), default=None)
ap.add_argument("--headless", action="store_true")
args = ap.parse_args()

driver_args = ["--servo", "priv"] if args.ckpt is None else ["--servo", "net", "--ckpt", str(args.ckpt.resolve()), *LABEL]
sys.argv = [str(CHECK_RISE), "--out", str(args.out), "--headless", "--slop", "--repeats", "4", "--seed", str(args.seed),
            "--hold-s", str(args.hold_s), *driver_args, *(("--knee-set", args.knee_set) if args.knee_set else ())]
_spec = importlib.util.spec_from_file_location("check_rise", CHECK_RISE)
CR = importlib.util.module_from_spec(_spec)
sys.modules["check_rise"] = CR
_spec.loader.exec_module(CR)

import torch  # noqa: E402  (after Kit)

N, dt, dev, IN = CR.N, CR.dt, CR.dev, CR.IN

if args.fault in CURRENT:
    _frame_values = CR.contract._frame_values
    CR.contract._frame_values = lambda counts, duty, ma, ids: _frame_values(counts, duty, ma * CURRENT[args.fault], ids)
elif args.fault == "missed_ticks":
    _redraw = CR.contract.redraw

    def redraw(ids, *a, **k):
        out = _redraw(ids, *a, **k)
        CR.contract.miss_p[ids] = float(CR.contract.sim["tick"]["miss_p"]["hi"])
        return out

    CR.contract.redraw = redraw
elif args.fault in FR_DRAG_A:
    _duty_redraw, FR = CR.duty.redraw, CR.KIT.LEGS.index("FR")

    def duty_redraw(ids):                       # before the contract's redraw, which reads the motor's constants
        out = _duty_redraw(ids)
        p = CR.duty.laws["knee"].p
        p["i_lim"][ids, FR], p["i_idle"][ids, FR] = FR_I_LIM_A, FR_DRAG_A[args.fault]
        return out

    CR.duty.redraw = duty_redraw

# where the frame, the observation's first part, has the ZED's roll and pitch
_at, RP = 0, None
for f in CR.CONTRACT["layout"]["frame"]:
    if f["name"] == "imu_zed_rp":
        RP = (slice(_at, _at + int(f["n"])), float(f["scale"]), float(f["offset"]))
    _at += int(f["n"])

runs = {k: [torch.zeros((N, 12), device=dev), torch.zeros((N, 12), device=dev)] for k in ("cap", "i_lim")}
i_lim_ticks, hold_ticks = torch.zeros(N, device=dev), torch.zeros(N, device=dev)
crouched = torch.zeros(N, dtype=torch.bool, device=dev)
log = {k: [] for k in ("phase", "lifted", "gap", "rods", "rp")}


def longest(name: str, on: torch.Tensor) -> None:
    run, best = runs[name]
    run[:] = torch.where(on, run + dt, torch.zeros_like(run))
    torch.maximum(best, run, out=best)


def measured(drive):
    def step(obs, s):
        dh, dk = drive(obs, s)
        on = (s["phase"] < 2)[:, None]
        longest("cap", on & torch.cat([dh.abs() >= s["cap_h"], dk.abs() >= s["cap_k"]], dim=1))
        laws = [CR.duty.laws[t] for t in ("hip", "knee")]
        full = on & torch.cat([law.current >= 0.99 * law.p["i_lim"] for law in laws], dim=1)      # the last substep's
        longest("i_lim", full)
        hold = s["phase"] == 1
        i_lim_ticks.add_(torch.where(hold, full.float().mean(dim=1), torch.zeros_like(i_lim_ticks)))
        hold_ticks.add_(hold.float())
        if s["t"] < CROUCH_S:
            crouched.logical_or_((dh < -laws[0].p["dead_band"]).all(dim=1))
        cols, scale, offset = RP
        for key, val in (("phase", s["phase"]), ("lifted", s["lifted"]), ("gap", CR.sc.corner_gaps().mean(dim=1) / IN),
                         ("rods", torch.cat([CR.term._hip_rod_len, CR.term._knee_rod_len], dim=1) * 1000.0),
                         ("rp", torch.rad2deg(obs[:, cols] / scale + offset))):
            log[key].append(val.detach().float().cpu())
        return dh, dk
    return step


drive, servo_cfg = CR.scoring_driver()
rnd = CR.rise(args.seed, measured(drive), hold_s=args.hold_s)
phase, lifted, gap, rods, rp = (torch.stack(log[k]) for k in ("phase", "lifted", "gap", "rods", "rp"))
sec, step5 = round(1.0 / dt), 5
smooth = rp[::step5].unfold(0, sec // step5, 1).median(dim=-1).values          # (time, N, 2), each the 1 s before it
at = torch.arange(smooth.shape[0]) * step5 + sec - step5                        # ... and the tick it ends at
change, level = (smooth - smooth[0]).abs().amax(dim=2), smooth.abs().amax(dim=2)

per = []
for i, row in enumerate(rnd["rows"]):
    h = (phase[:, i] == 1).nonzero().squeeze(-1)
    a, b = int(h[0]), int(h[-1]) + 1
    still = slice(a + round(SETTLED_S / dt), b)
    err = gap[:, i] - gap[0, i] - row["rise_in"]
    powered, up = phase[at, i] < 2, lifted[at, i] > 0
    per.append({
        "env": i, "kind": row["kind"], "band": row["band"], "end": row["end"],
        "still_rod_mm": float((rods[still, i].amax(dim=0) - rods[still, i].amin(dim=0)).max()),
        "still_height_in": float(gap[still, i].max() - gap[still, i].min()),
        "height_err_in": {t: float(err[a + (t - 1) * sec:a + t * sec].mean()) for t in HEIGHT_AT_S if t <= args.hold_s},
        "at_cap_s": float(runs["cap"][1][i].max()), "at_i_lim_s": float(runs["i_lim"][1][i].max()),
        "at_i_lim_share": float(i_lim_ticks[i] / hold_ticks[i]),
        "tilt_from_level_deg": float(level[powered & up, i].max()) if bool((powered & up).any()) else None,
        "tilt_change_deg": float(change[powered, i].max()), "crouch": bool(crouched[i])})
(args.out / "checks.json").write_text(json.dumps({
    "driver": "teacher" if args.ckpt is None else "net", "servo_cfg": servo_cfg, "seed": args.seed, "hold_s": args.hold_s,
    "fault": args.fault, "knee_set": args.knee_set, "nan_seen": rnd["nan_seen"], "missed_ticks": CR.contract.missed, "rows": rnd["rows"],
    "checks": per}) + "\n")
print("CHECKS", json.dumps({"seed": args.seed, "fault": args.fault, "knee_set": args.knee_set, "nan_seen": rnd["nan_seen"],
                            "bar": CR.GATES.bar({args.seed: rnd["rows"]})}), flush=True)
os._exit(0)
