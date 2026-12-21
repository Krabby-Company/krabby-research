#!/usr/bin/env python3
"""P6a2 PR D: the DRAFT provisional band table (plan section 4, "Provisional bands"; DESIGN decision 6), read from the
code that draws each part, so the table cannot drift from the draws: the duty law's priors (``duty_actuator.py``, PR B),
the hip pin widths (``pin_knobs.py``, PR A, u widened here), the contract's sensor and bus bands
(``firmware/stm/obs_contract.json``, PR C) and sn3's scenario draws. P6b replaces the numbers and owns G1.

Each row: part, joint or scope, centre, low, high, the draw's shape, its source (as the code states it), and ``pilot?``:
whether step 9's pilot may move it (``yes`` = the pilot reads it directly; ``maybe`` = the pilot's result bears on it).

  python3 band_table.py [--out ../results/bands_draft.md]
"""
from __future__ import annotations

import argparse
import importlib.util
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
EXPS = HERE.parents[1]
TASKS = EXPS.parents[1]
REPO = TASKS.parents[2]
MDP = TASKS / "crab_hex_forward_task" / "mdp"
PIN_KNOBS = TASKS / "crab_hex_omni_task/config/crab_hex/pin_knobs.py"
SLOP_KNOBS = TASKS / "crab_hex_omni_task/config/crab_hex/slop_knobs.py"
CONTRACT = REPO / "firmware/stm/obs_contract.json"

#: (part key) -> pilot? : the numbers step 9's pilot reads or bears on (plan step 9: "before the pass numbers and the
#: provisional pin and stall bands are fixed").
PILOT = {("sla08", "f_stall"): "yes", ("sla08", "k_f"): "yes", ("sla08", "i_lim"): "maybe",
         ("sla08", "f_hold"): "yes", ("sla08", "creep"): "yes", ("sla08", "creep_p"): "yes",
         ("yh8", "i_lim"): "yes", ("yh8", "f_stall"): "maybe", ("yh8", "f_hold"): "maybe",
         ("pins", "u_in"): "yes", ("pins", "d_in"): "yes", ("pins", "r_in"): "maybe", ("pins", "phase_deg"): "maybe",
         ("env", "duty_cap"): "maybe", ("sla08", "v_max"): "maybe"}


#: P6b PR 3 (Nick 12-20, F1 "leave it"): what the sim does with a drawn ramp, for G1 to compare logs against, beside
#: the drawn t_ramp. Time from duty 0 to 1 until the rod's speed reaches 63 % of its no-load speed, every parameter at
#: its centre, no breakaway, a leg in the air (joint inertia 0.05-1 kg m^2), in a CPU toy of Isaac's loop (the unit
#: tests' ``_pd_plant`` and a single-joint copy of it): (value, low, high, source). No robot log resolves a rise this
#: short (P3a sitting 1's SLA08 start is about 0.25 s, its breakaway).
EFFECTIVE_T63 = {
    "hip": (0.045, 0.045, 0.16, "SLA08 hip, PD 16000 / 600, in the air, with the rod moving in hw_2026_11_24_sla08's "
                                "450-650 mm window: 45 ms at a 117-120 mm lever (55 ms at 1 kg m^2; the table rise's "
                                "levers), 45-75 ms at 94-120 mm (the belly stand's), 85-110 ms at 77 mm, 120-160 ms at "
                                "66 mm (the whole feasible map's levers are 74-120 mm, nominal pins). Under ~45 mm "
                                "lever needs a rod past 643 mm, outside any feasible pose (the map's longest is 623 "
                                "mm); extending from 640 mm the rod meets the window's end before 63 %. The drawn ramp "
                                "alone gives ~20 ms: the rest is the substep solve's coupling (#45's F1, left by Nick "
                                "12-20). Toy, not Isaac. Loaded, in Isaac (#45's rise probe, group B: 100 mm step, "
                                "centre parameters, 48 hip rods at full duty), the time to 63 % of each rod's own "
                                "settled speed (about 0.3 of no-load), net of the drawn 40 ms breakaway, is p50 85 ms "
                                "on both main and this branch (p10 / p90 60 / 105 ms main, 50 / 100 ms branch): F1's "
                                "change does not move it"),
    "knee": (0.025, 0.025, 0.025, "YH8 knee, PD 6000 / 200, 72 mm lever: 25 ms at 0.05-1 kg m^2 (the coupling is "
                                  "negligible at the YH8's slope). Toy, not Isaac"),
    "yaw": (0.040, 0.040, 0.040, "Z5D120 at the cam: the law at no load (the cam's velocity target, no PD coupling), "
                                 "the drawn 50 ms ramp after the 4 ms wake"),
}

#: P6b PR 3 (Nick 12-20, F2 "leave it"): the substep solve leaves a 100 Hz (period-2) ripple in the modelled current;
#: the board's filter passes about a third of it to STATUS. A known sim artifact; G1's statistics average over whole
#: pulses and strokes.
RIPPLE_NOTE = ("The modelled current carries a known sim artifact (P6b PR 3, F2, left by Nick 12-20): a 100 Hz ripple "
               "from the substep solve, passed by the board's filter at about a third of its size (on #45's SLA08 rise "
               "probe, period-2 amplitude of the true current p99 100 mA hip / 130 mA knee, so about 32 / 41 mA in "
               "STATUS). G1's statistics average over whole pulses and strokes.")

#: P6b PR 2 (2026-12-21): the SLA08 slop bands, as the slop knobs the check arms. ``lo:hi:S``: one common value per robot
#: over ``lo:hi``, each leg within ``S`` of it (KV, RATIO: a factor). Sources: the construction check
#: (``plans/orin-stand-net/P6-duty-retrain/SLA08-SLOP-BANDS-CONSTRUCTION-CHECK.md``, "check" below) for what the build
#: implies, the leg-slop campaign (``2026-11-30_leg_slop/results/slop_centres.md``) for the ranges it left alone. No
#: HOME_HIP (refused on the SLA08 plant: the pot is absolute, PR C's contract draws its calibration error) and no
#: slew-gate parts (duty refuses them).
SLOP_ENV = {"KRABBY_DR_SLOP_KV": "2300:25000:1.5", "KRABBY_DR_SLOP_RATIO": f"{1 / 3!r}:3:1.5",
            "KRABBY_DR_SLOP_ZETA": "0.03:1", "KRABBY_DR_SLOP_PLAY": "0:7:2", "KRABBY_DR_SLOP_YAW": "15:40",
            "KRABBY_DR_SLOP_HOME_KNEE": "0:20", "KRABBY_DR_SLOP_TOE": "0:3:1.5"}
#: Their centres (the check's centre robot): KV the likely 4-9 kN/m's geometric middle, PLAY's and TOE's midpoints, the
#: campaign's ratio, zeta and yaw, no knee linkage error.
SLOP_CENTRE = {"kv": 6000.0, "ratio": 1.0, "zeta": 0.5, "play_mm": 3.5, "yaw_counts": 27.0, "home_knee_counts": 0.0,
               "toe_in": 1.5}
SLOP_WHAT = {"kv": ("series spring's elastic part, vertical-equivalent [N/m]",
                    "common per env, triangular in log, peak 6 kN/m; each leg x or / up to 1.5, log-uniform, held "
                    "inside the band",
                    "check: bolts rocking and bearing in the plywood holes, to 25 kN/m, likely 4-9; lash take-up is "
                    "PLAY's alone. Low end: the robot stood, and the campaign's stance model needs 2291 N/m "
                    "(slop_centres.md; Nick 12-21, was 1.5 kN/m). 1.5 per leg: covers run 8's per-leg give, 3.0 / 2.0 / "
                    "1.5 in, read as stiffness (up to 2x between legs)"),
             "ratio": ("knee / hip rod-axial stiffness",
                       "common per env, log-uniform; each leg x or / up to 1.5, log-uniform, held inside the band",
                       "campaign: covers the SLA08 rod's unknown stiffness; check: 0.5-2, the same parts on all six legs. "
                       "Nobody has measured the split on any leg; the 1.5 is a stand-in"),
             "zeta": ("damping ratio", "uniform, per env and joint",
                      "low end 0.03 from the check (0.03-0.3 at the joint); the top is the campaign's"),
             "play_mm": ("rod-pin lash, full width [mm]",
                         "common per env, uniform; each joint within 2 mm of it, uniform, held inside the band",
                         "campaign S2-a's 0-7 mm; check: 1-5 mm typical, to 8 worn. The 2 mm is a stand-in (Nick 12-21, was "
                         "1): nobody has measured how one robot's joints differ. Half band = 0.5 lash / the NOMINAL rod "
                         "arm (not the drawn pins')"),
             "yaw_counts": ("yaw backlash, full width [counts]", "uniform, per env and leg",
                            "campaign; check: consistent (10-50)"),
             "home_knee_counts": ("knee linkage error [counts of rod]", "magnitude uniform, random sign, per env and leg",
                                  "check: +-3-5 mm of linkage error (20 counts is 3.75 mm); homing itself repeats to "
                                  "+-0.5 mm. No hip twin on the SLA08 (absolute pot)"),
             "toe_in": ("toe hangs lower [in]",
                        "common per env, uniform; each leg within 1.5 in of it, uniform (so a leg spans -1.5 to 4.5)",
                        "check: common 0-3 in, per leg +-1 to 1.5 (the wide end taken)")}


def slop_bands(env=None):
    """``{spec key: (centre, lo, hi)}`` of the armed knobs in ``env`` (default :data:`SLOP_ENV`), parsed by the slop
    knobs (signed for the knee home; a common band's own range, without its per-leg spread); a centre outside its range
    (a control run's fixed value) is the range's low end."""
    sk = _load(SLOP_KNOBS, "_bt_slop_knobs")
    spec = sk.slop_spec(sk.parse_slop_knobs(dict(SLOP_ENV if env is None else env)))
    out = {}
    for key, c in SLOP_CENTRE.items():
        if spec[key] is None:
            continue
        lo, hi = spec[key][:2]
        if key == "home_knee_counts":
            lo = -hi
        out[key] = (c if lo <= c <= hi else lo, lo, hi)
    assert not any(spec[k] for k in ("home_hip_counts", "deadzone_counts", "breakaway_s", "ramp_s", "rod_obs"))
    return out


def _load(path: Path, name: str):
    spec = importlib.util.spec_from_file_location(name, str(path))
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


def fmt(x):
    if x is None:
        return "-"
    if isinstance(x, float):
        return f"{x:.4g}"
    return str(x)


def rows():
    da = _load(MDP / "duty_actuator.py", "_bt_duty")
    pk = _load(PIN_KNOBS, "_bt_pins")
    hp = _load(MDP / "hip_pin_dr.py", "_bt_hip_pin_dr")
    out = []
    joint_of = {"sla08": "hip (SLA08)", "yh8": "knee (YH8; also hip on the legacy / hw1124 plants)",
                "z5d120": "yaw (Z5D120, at the cam)"}
    units = {"v_max": "m/s (rad/s yaw)", "f_stall": "N (N.m yaw)", "k_f": "N/A", "i_idle": "A", "i_lim": "A",
             "f_hold": "N", "creep": "m/s per N past the hold", "creep_p": "chance a joint creeps",
             "f_hold_likely": "N; centre: the share of hips drawn inside"}
    for motor, pri in da.MOTOR_PRIORS.items():
        for name, (c, lo, hi, src) in pri.items():
            shape = {"creep_p": "Bernoulli, per env and joint", "f_hold_likely": "f_hold's draw: uniform inside, per env and joint"}.get(
                name, "triangular, per env and joint")
            if name == "f_hold" and "f_hold_likely" in pri:
                shape = "piecewise uniform (f_hold_likely, next row), per env and joint"
            out.append(("motor law", f"{joint_of[motor]}: {name} [{units.get(name, '')}]", c, lo, hi, shape, src,
                        PILOT.get((motor, name), "")))
    for role, pri in da.ROLE_PRIORS.items():
        for name, (c, lo, hi, src) in pri.items():
            out.append(("motor law", f"{role}: {name} [s]", c, lo, hi, "triangular, per env and joint", src, ""))
        c, lo, hi, src = EFFECTIVE_T63[role]
        out.append(("sim behaviour (not drawn)", f"{role}: effective 63 % rise, duty 0 to 1, no load [s]", c, lo, hi,
                    "measured", src, ""))
    for name, (c, lo, hi, src) in da.COMMON_PRIORS.items():
        out.append(("motor law", f"all: {name}", c if c is not None else "k_f I_idle / (F_stall + k_f I_idle)", lo,
                    hi, "triangular, per env and joint", src, ""))
    for name, (c, lo, hi, src) in da.ENV_PRIORS.items():
        shape = "triangular, per env and joint type" if name == "duty_cap" else "triangular, per env"
        out.append(("firmware / runtime", name, c, lo, hi, shape, src, PILOT.get(("env", name), "")))
    c, lo, hi, src = da.VREF_BAND_MV["yh8"]
    out.append(("motor law", "knee (YH8): VREF band [mV] -> i_lim at 3.3 mA/mV (da.VREF_BAND_MV: the band's "
                "centre, not a VREF of record)", c, lo, hi, "triangular (as i_lim)",
                src + ". No knee VREF of record yet: P3a sitting 1 recorded only a provisional YH8 seek pair (400 mV "
                "at duty 0.5), and P3b's ladder sets the knee's pair; the sitting-1 strokes ran at 1000 mV, the "
                "pilot's case c (Nick 12-18); Nick 12-18: keep 1000-3000 mV", "yes"))
    m = hp.MEASURED_MOUNT_2026_12_18
    for key in pk.SPEC_KEYS:
        half = pk.DEFAULT_HALF_WIDTHS[key]
        src = {"u_in": f"PR A's 1.0 in widened to 1.25 in by PR D: the measured body pin is {abs(m['du'])} in inboard "
                       "(step 5a, mount-check/READINGS.md; Nick 12-18: make sure the range covers it)",
               "d_in": f"PR A (CAD hole + clevis, the plate ~1.7 in shorter than CAD); the measured pin is {m['dd']} in "
                       "lower, inside",
               "r_in": "PR A (~10% of 4.74 in; the knee lever came out 1.76 in off CAD); not measured",
               "phase_deg": "PR A (the measured leg's fit put its hip pin 3.2 deg off the femur axis); not measured"}[key]
        out.append(("hip pins (SLA08 plant)", f"body/femur pin offset {key}", 0.0, -half, half,
                    "common per env, uniform; each leg within 1/8 in more" + (" of arc" if key == "phase_deg" else "")
                    + ", uniform", src + f"; per leg {hp.LEG_HALF_IN:g} in: plates cut from one file (P6b PR 2)",
                    PILOT.get(("pins", key), "")))
    for key, (c, lo, hi) in slop_bands().items():
        what, shape, src = SLOP_WHAT[key]
        out.append(("leg slop (SLA08 plant)", what, c, lo, hi, shape, src, ""))
    contract = json.loads(CONTRACT.read_text())

    def walk(node, path):
        if isinstance(node, dict):
            if "centre" in node and "lo" in node:
                out.append(("contract (sensors, bus, IMUs)", path, node["centre"], node["lo"], node["hi"],
                            "triangular", str(node.get("source", "")), ""))
                return
            if "value" in node:
                out.append(("contract (sensors, bus, IMUs)", path, node["value"], None, None, "fixed",
                            str(node.get("source", "")), ""))
                return
            for k, v in node.items():
                walk(v, f"{path}.{k}" if path else k)

    walk(contract["sim"], "")
    sn3 = "sn3's scenario (sn3_train.py / sn3_res0.py), carried over by the P6a2 plan; the check's draws"
    out += [("scenario", "table height [in]", 23.0, 22.5, 24.0, "uniform", sn3 + " (DESIGN decision 4); centre = sn3's nominal 23.0, the check's centre "
             "draw (the band's midpoint is 23.25)", ""),
            ("scenario", "rise [in]", 3.0, 2.0, 4.0, "uniform", sn3 + " at 5 mm/s, hold 5 s, then duty 0", ""),
            ("scenario", "table pitch, front up [deg]", 2.6, 1.5, 3.5, "uniform", sn3 + " (TILT_NOMINAL 2.6)", ""),
            ("scenario", "table roll [deg]", 0.0, -1.0, 1.0, "uniform", sn3, ""),
            ("scenario", "per-leg floor clearance [mm]", 0.0, -25.0, 25.0, "uniform, per leg",
             sn3 + " (clear_in U(-25, 25) mm about the fitted clearance); the pilot ran level pads", "maybe"),
            ("scenario", "robot mass [kg]", 159.3, 128.0, 159.3, "uniform", "sn3's mass band; DESIGN decision 6 "
             "(Nick 12-18: keep the weight estimates); the pilot ran the plant's 159.3 kg", "maybe")]
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(HERE.parent / "results" / "bands_draft.md"))
    a = ap.parse_args()
    lines = ["# P6a2 PR D: DRAFT provisional band table", "",
             "Generated by `scripts/band_table.py` from the code that draws each part (do not edit by hand). DRAFT: "
             "P6b replaces the numbers and owns G1. Nick 12-18, after the pilot: keep sn3's pass numbers; the SLA08 "
             "stall band's low end 700 N (was 450); the knee VREF band stays 1000-3000 mV. `pilot?`: yes = the "
             "pilot reads it directly, maybe = the pilot's result bears on it.", "",
             "Leg slop on the SLA08 plant (P6b PR 2, 2026-12-21): `SLOP_ENV`. Stiffness, the knee / hip split, "
             "lash, toe drop and the hip pins each draw one common value per robot and a small per-leg spread about it; "
             "`low` and `high` are the common value's. No hip home offset and no slew-gate parts.", "",
             RIPPLE_NOTE, "",
             "Current limits: every drawn `i_lim` is capped at the board's 9.9 A (3000 mV, `leg_config_valid`; P6b PR "
             "3, Nick 12-20), so the SLA08's 8-12 A band draws at most 9.9 A. `read_scale` stays 1-3, centre 2.", "",
             "| part | what | centre | low | high | draw | pilot? | source |", "|---|---|---|---|---|---|---|---|"]
    for part, what, c, lo, hi, shape, src, pilot in rows():
        src = " ".join(str(src).split()).replace("|", "/")
        lines.append(f"| {part} | {what} | {fmt(c)} | {fmt(lo)} | {fmt(hi)} | {shape} | {pilot} | {src} |")
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out).write_text("\n".join(lines) + "\n")
    print(f"wrote {a.out} ({len(lines) - 8} rows)")


if __name__ == "__main__":
    main()
