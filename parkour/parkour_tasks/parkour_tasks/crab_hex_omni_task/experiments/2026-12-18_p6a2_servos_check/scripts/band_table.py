#!/usr/bin/env python3
"""The band table, read from the code that draws each part, so the table cannot drift from the draws: the duty law's
priors (``duty_actuator.py``), the hip pin widths (``pin_knobs.py``), the slop bands, the contract's sensor and bus
bands (``firmware/stm/obs_contract.json``) and the rise's scenario draws (``check_rise.py``). P6a2 PR D wrote it as a
DRAFT (``../results/bands_draft.md``); P6b PR 4 makes it the final table
(``2026-12-20_p6b_bands/results/bands_final.md``).

Each row: part, joint or scope, centre, low, high, the draw's shape, ``pilot?`` (P6a2 step 9's pilot: ``yes`` = it read
it directly, ``maybe`` = its result bears on it), ``stand-in?`` (``yes``: the centre or a bound rests on no label figure
or measurement, as its source says), where today's robot sits (a measurement, G1's percentile, or "not measured"), and
its source (as the code states it).

  python3 band_table.py [--out ../../2026-12-20_p6b_bands/results/bands_final.md]
"""
from __future__ import annotations

import argparse
import ast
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


#: Where today's robot sits, by row key (P6b PR 4). G1 = ``2026-12-20_p6b_bands/results/g1/g1_verdict.md``: the
#: logs' own duty and VREF through 256 robots drawn from these bands; "pct" is the log's percentile in that ensemble.
#: The bench SLA08 and YH8 are P3a sitting 1's (desk extracts, run logs not on the desktop) and P1's 12-14 G4 capture;
#: the yaw is the 12-17 pulses. A reading's percentile includes the drawn read scale.
G1 = "G1 (results/g1/g1_verdict.md)"
TODAY = {
    ("sla08", "v_max"): f"{G1}: mid-stroke 162-194 counts/s at duty 0.5 / 1000 mV, pct 19-60; 87 at 0.27 / 500 mV, pct "
                        "57-58; 96-98 at the stick's ~0.3, pct 47-54",
    ("sla08", "f_stall"): "not measured (Denny's measurement pending)",
    ("sla08", "i_idle"): f"{G1}: running readings 0.90-1.25 A, pct 49-72",
    ("sla08", "i_lim"): "set by the VREF; not measured",
    ("sla08", "f_hold"): "not measured (no log of the robot resting at duty 0)",
    ("sla08", "f_hold_likely"): "not measured",
    ("sla08", "creep"): "not measured", ("sla08", "creep_p"): "not measured",
    ("yh8", "v_max"): f"{G1}: mid-stroke 123-152 counts/s at duty ~0.3 / 1000 mV, pct 52-88; 261-262 at 0.5 / 300 and "
                      "1000 mV, pct 89-90; at 0.5 / 200 mV 220 (- leg), pct 31, and 188 (+ leg), pct 14: G1's known "
                      "exception (Nick 12-21; the stroke at its current limit, which the law doesn't model; inside "
                      "only because 13 % of drawn knees can't move at that limit)",
    ("yh8", "i_idle"): f"{G1}, on the band to 0.9 A: running readings 0.61-0.68 A, pct 83-89; pulse readings 0.65-0.73 "
                       "A, pct 86-93. The robot's front right knee, rubbing: 1.3-2.5 A over a stand's travel (P3b)",
    ("yh8", "i_lim"): "set by the VREF: 500-1000 mV on record (P3a), no VREF of record",
    ("yh8", "f_hold"): "held its load (at least 1 kN shown, construction check); where it slips isn't measured",
    ("z5d120", "v_max"): f"{G1}: 8 and 10 counts on +-0.15 pulses at 100 mV, shown, not judged",
    ("z5d120", "i_idle"): f"{G1}: not known: it moved at VREF 100 mV, but the board read 0.62-0.99 A there against a "
                          "nominal 0.33 A limit, so G1 shows its rows and doesn't judge them (Nick 12-22)",
    ("z5d120", "i_lim"): "set by the VREF; not measured",
    ("hip", "t_brk"): f"{G1}: 0.24-0.30 s on the 500 mV commissioning pulses, pct 58-79; 0.13 s on a stick jog, pct 14",
    ("knee", "t_brk"): f"{G1}: 0.08-0.10 s on the commissioning pulses (20 Hz samples), pct 23-41",
    ("yaw", "t_brk"): f"{G1}: see i_idle", ("yaw", "tau_coast"): "the 12-17 capture coasted under 1 count",
    ("all", "read_scale"): "stalled at 500 mV the SLA08 read 1.57-1.75 A against 1.65 nominal; the YH8 peaked at 659 "
                           f"and 874 mA at 200 mV against 660 (P3a sitting 1). {G1}: the SLA08's readings sit at pct "
                           "49-75, the YH8's at 83-93",
    ("all", "dead_band"): f"{G1}: the yaw's 8-10 counts at duty 0.15",
    ("yh8", "vref"): "500 mV commissioned and saved, 1000 mV stroked (P3a sitting 1)",
    ("pins", "u_in"): "-1.06 in (mount check, one leg)", ("pins", "d_in"): "-0.38 in (mount check, one leg)",
    ("slop", "kv"): "the old lowerings' pooled 1.5 in per leg sits at p20 of the robot's standing sag "
                    "(results/g1/g1_sag.json)",
    ("slop", "toe_in"): "not measured on the SLA08 plant",
    ("contract", "hip_pot.pot_lo"): "2 (bench SLA08)", ("contract", "hip_pot.pot_hi"): "594 (bench SLA08)",
    ("contract", "knee_hall.counts_per_mm_error"): "10.58 vs 10.62 counts/mm (bench YH8)",
    ("contract", "knee_hall.home_error_mm"): "4.5 mm (the front right knee's travel by its bare rod, P3b sitting 2)",
    ("contract", "knee_hall.limit_lo_inset_mm"): "47 mm (the front right knee held to 1000 counts, P3b sitting 2)",
    ("contract", "yaw_hall.period"): "961-1002 (old yaw calibration)",
    ("scenario", "mass_kg"): "not weighed (estimates)",
}
#: Stand-ins whose sources don't say so in words: the SLA08's hold (an estimate, PR 2's construction check) and the IMU
#: rows P2b's measurements replace (sn3's IMU model, the rates on record).
STAND_IN = {("sla08", "k_f"), ("sla08", "f_hold"), ("sla08", "f_hold_likely"), ("contract", "imu.zed.rate_hz"),
            ("contract", "imu.separate.rate_hz"), ("contract", "imu.gyro_noise"), ("contract", "imu.accel_noise")}
STAND_IN_WORDS = ("stand-in", "provisional", "not on the label", "no measurement", "no yaw measurement")


def stand_in(key, src) -> str:
    return "yes" if key in STAND_IN or any(w in str(src).lower() for w in STAND_IN_WORDS) else ""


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


def rise_scenario():
    """``check_rise.py``'s ``SCENARIO`` and its (top level, coarse amplitude there), read from its source (the script
    starts Isaac on import)."""
    tree = ast.parse((HERE / "check_rise.py").read_text())
    found = {}
    for node in tree.body:
        if isinstance(node, ast.Assign) and len(node.targets) == 1:
            t = node.targets[0]
            if isinstance(t, ast.Name) and t.id == "SCENARIO":
                found["SCENARIO"] = ast.literal_eval(node.value)
            elif isinstance(t, ast.Tuple) and [getattr(e, "id", None) for e in t.elts] == ["TOP_LEVEL_DEFAULT",
                                                                                   "COARSE_MM_DEFAULT"]:
                found["top"] = ast.literal_eval(node.value)
    return found["SCENARIO"], found["top"]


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
                        PILOT.get((motor, name), ""), (motor, name)))
    for role, pri in da.ROLE_PRIORS.items():
        for name, (c, lo, hi, src) in pri.items():
            out.append(("motor law", f"{role}: {name} [s]", c, lo, hi, "triangular, per env and joint", src, "",
                        (role, name)))
        c, lo, hi, src = EFFECTIVE_T63[role]
        out.append(("sim behaviour (not drawn)", f"{role}: effective 63 % rise, duty 0 to 1, no load [s]", c, lo, hi,
                    "measured", src, "", (role, "t63")))
    for name, (c, lo, hi, src) in da.COMMON_PRIORS.items():
        out.append(("motor law", f"all: {name}", c if c is not None else "k_f I_idle / (F_stall + k_f I_idle)", lo,
                    hi, "triangular, per env and joint", src, "", ("all", name)))
    for name, (c, lo, hi, src) in da.ENV_PRIORS.items():
        shape = "triangular, per env and joint type" if name == "duty_cap" else "triangular, per env"
        out.append(("firmware / runtime", name, c, lo, hi, shape, src, PILOT.get(("env", name), ""), ("env", name)))
    c, lo, hi, src = da.VREF_BAND_MV["yh8"]
    out.append(("motor law", "knee (YH8): VREF band [mV] -> i_lim at 3.3 mA/mV (da.VREF_BAND_MV: the band's "
                "centre, not a VREF of record)", c, lo, hi, "triangular (as i_lim)",
                src + ". No knee VREF of record yet: P3a sitting 1 recorded only a provisional YH8 seek pair (400 mV "
                "at duty 0.5), and P3b's ladder sets the knee's pair; the sitting-1 strokes ran at 1000 mV, the "
                "pilot's case c (Nick 12-18); Nick 12-18: keep 1000-3000 mV", "yes", ("yh8", "vref")))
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
                    PILOT.get(("pins", key), ""), ("pins", key)))
    for key, (c, lo, hi) in slop_bands().items():
        what, shape, src = SLOP_WHAT[key]
        out.append(("leg slop (SLA08 plant)", what, c, lo, hi, shape, src, "", ("slop", key)))
    contract = json.loads(CONTRACT.read_text())

    def walk(node, path):
        if isinstance(node, dict):
            if "centre" in node and "lo" in node:
                out.append(("contract (sensors, bus, IMUs)", path, node["centre"], node["lo"], node["hi"],
                            node.get("shape", "triangular"), str(node.get("source", "")), "", ("contract", path)))
                return
            if "value" in node:
                out.append(("contract (sensors, bus, IMUs)", path, node["value"], None, None, "fixed",
                            str(node.get("source", "")), "", ("contract", path)))
                return
            for k, v in node.items():
                walk(v, f"{path}.{k}" if path else k)

    walk(contract["sim"], "")
    sc, top = rise_scenario()
    TOP_LEVEL, COARSE_TOP_MM = top
    sn3 = "sn3's scenario (sn3_train.py / sn3_res0.py), carried over by the P6a2 plan; check_rise.py's SCENARIO"
    out += [("scenario", "table height [in]", *sc["table_in"], "uniform", sn3 + " (DESIGN decision 4); since P6b PR 1 "
             "the table top is that height above the mean terrain under the six toes (as the tape read it); centre = "
             "sn3's nominal 23.0, the check's centre draw (the band's midpoint is 23.25)", "",
             ("scenario", "table_in")),
            ("scenario", "rise [in]", *sc["rise_in"], "uniform", sn3 + " at 5 mm/s, hold 5 s, then duty 0", "",
             ("scenario", "rise_in")),
            ("scenario", "table pitch, front up [deg]", *sc["tilt_pitch_deg"], "uniform", "P6b PR 1: front-down "
             "through level to front-up (P6 DESIGN decision 4; was sn3's 1.5-3.5); centre = sn3's TILT_NOMINAL 2.6, "
             "the check's centre draw", "", ("scenario", "tilt_pitch_deg")),
            ("scenario", "table roll [deg]", *sc["tilt_roll_deg"], "uniform", sn3, "", ("scenario", "tilt_roll_deg")),
            ("scenario", "ground under the toes: coarse layer amplitude [mm]", 0.0, 0.0, COARSE_TOP_MM,
             f"by terrain row: {COARSE_TOP_MM / TOP_LEVEL:g} mm a row, rows 0-{TOP_LEVEL} uniform; a flat column, a "
             "spot within +-2.9 m of the tile centre", "P6b PR 1 (sn3's per-leg floor clearances and pads removed): "
             "SH's field generator's flat columns (the fine +-2 cm roughness) plus the coarse layer "
             "(KRABBY_FIELD_COARSE, knots 1 m apart, within +-amplitude); the pilot's top, level 9 at 45 mm (Nick "
             "12-20); centre = level 0, the check's centre and mount rows", "", ("scenario", "ground")),
            ("scenario", "robot mass [kg]", *sc["mass_kg"], "uniform", "sn3's mass band; DESIGN decision 6 "
             "(Nick 12-18: keep the weight estimates); the pilot ran the plant's 159.3 kg", "maybe",
             ("scenario", "mass_kg"))]
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(EXPS / "2026-12-20_p6b_bands" / "results" / "bands_final.md"))
    a = ap.parse_args()
    lines = ["# P6b: the final band table (PR 4)", "",
             "Generated by `2026-12-18_p6a2_servos_check/scripts/band_table.py` from the code that draws each part (do "
             "not edit by hand); P6a2's draft is `2026-12-18_p6a2_servos_check/results/bands_draft.md`. Nick 12-18, "
             "after the pilot: keep sn3's pass numbers; the SLA08 stall band's low end 700 N (was 450); the knee VREF "
             "band stays 1000-3000 mV. `pilot?`: yes = P6a2's pilot read it directly, maybe = its result bears on it. "
             "`stand-in?`: yes = the centre or a bound rests on no label figure or measurement, as its source says. "
             "`today`: where today's robot sits, a measurement or G1's percentile (`results/g1/g1_verdict.md`: each "
             "log's duty and VREF through 256 robots drawn from these bands), else not measured.", "",
             "P6b PR 4 changed two bands (Nick 12-22; their sources say why): the current reading's scale to 0.88-1.12, "
             "centre 1 (was 1-3, centre 2), and the YH8's idle current's top to 0.9 A (was 0.6). The YH8's speed band "
             "stays 40-56 mm/s; run 14's 200 mV stroke is G1's one known exception (Nick 12-21).", "",
             "Since then (Nick 12-27, `2026-12-27_p6c_knee_range`): four of the knee's bands are wider, for a knee held to "
             "1000 counts from its curled end and for what P3b measured on the robot: its lower limit's inset, its home "
             "error, the YH8's idle current (it carries the leg's drag) and its hold.", "",
             "And (Nick 12-28, `2026-12-28_p6_hip_ends`): the hip pot's play reaches 0 mm (was 2).", "",
             "Leg slop on the SLA08 plant (P6b PR 2, 2026-12-21): `SLOP_ENV`. Stiffness, the knee / hip split, "
             "lash, toe drop and the hip pins each draw one common value per robot and a small per-leg spread about "
             "it; `low` and `high` are the common value's. No hip home offset and no slew-gate parts.", "",
             RIPPLE_NOTE, "",
             "Current limits: every drawn `i_lim` is capped at the board's 9.9 A (3000 mV, `leg_config_valid`; P6b PR "
             "3, Nick 12-20), so the SLA08's 8-12 A band draws at most 9.9 A.", "",
             "| part | what | centre | low | high | draw | pilot? | stand-in? | today | source |",
             "|---|---|---|---|---|---|---|---|---|---|"]
    n = 0
    for part, what, c, lo, hi, shape, src, pilot, key in rows():
        src = " ".join(str(src).split()).replace("|", "/")
        today = TODAY.get(key, "-" if key[0] in ("contract", "env") or key[1] == "t63" else "not measured")
        lines.append(f"| {part} | {what} | {fmt(c)} | {fmt(lo)} | {fmt(hi)} | {shape} | {pilot} | {stand_in(key, src)} "
                     f"| {today.replace('|', '/')} | {src} |")
        n += 1
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out).write_text("\n".join(lines) + "\n")
    print(f"wrote {a.out} ({n} rows)")


if __name__ == "__main__":
    main()
