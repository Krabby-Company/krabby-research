"""Summarize check_rise.py runs (P6b PRs 1 and 2) into one results JSON: each run's verdict, the lifted-only columns, a
per-level table of the random draws (slop: per stiffness too), and the falls.

  python summarize.py OUT.json NAME=RUN_DIR[=WHAT] ...

RUN_DIR holds the run's ``check.json``. Numbers come from it alone.
"""
import json
import statistics as st
import sys


def lifted_cols(rnd):
    lifted = [e for e in rnd if e["lift_off_s"] is not None]
    return {"n_random": len(rnd),
            "g2_share": round(sum(e["G2_ok"] for e in rnd) / max(len(rnd), 1), 4),
            "g2_and_lifted": sum(e["G2_ok"] and e["lift_off_s"] is not None for e in rnd),
            "g2_share_of_lifted": round(sum(e["G2_ok"] for e in lifted) / max(len(lifted), 1), 4),
            "g3_robots_of_lifted": [sum(e["G3_unloaded"] for e in lifted), len(lifted)],
            "not_six_loaded": sum(not e["six_loaded_top"] for e in rnd),
            "falls": sum(e["G4_fell"] for e in rnd),
            "never_lifted": sum(e["lift_off_s"] is None for e in rnd)}


def g4_split(rows):
    """G4's falls (the row's ``G4_fell``, check_gates' rule: corners measured from the start, Nick 12-20) split by cause,
    beside the plane rule it replaced and a pure drop-from-start rule (figures only)."""
    tip = [e for e in rows if e["worst_abs_roll_pitch_deg"] > 15.0]
    out = {"falls": sum(e["G4_fell"] for e in rows), "tipped_past_15deg": len(tip),
           "corner_dropped_only": sum(e["G4_fell"] and e["worst_abs_roll_pitch_deg"] <= 15.0 for e in rows)}
    if rows and "corner_gap_min_per_corner_in" in rows[0]:
        plane = [e["worst_abs_roll_pitch_deg"] > 15.0 or e["corner_gap_min_in"] < -0.5 for e in rows]
        drop = [e["worst_abs_roll_pitch_deg"] > 15.0 or any(lo - st < -0.5 for lo, st in
                zip(e["corner_gap_min_per_corner_in"], e["corner_gap_start_in"])) for e in rows]
        gone = [e for pl, e in zip(plane, rows) if pl and not e["G4_fell"]]     # falls to the plane rule alone
        trips = sum(min(e["corner_gap_start_in"]) < -0.5 for e in gone)         # a corner past -0.5 in at the start
        out |= {"plane_rule_falls": sum(plane), "plane_rule_falls_not_counted_now": len(gone),
                "of_those_start_trips": trips, "of_those_sank_past_later": len(gone) - trips,
                "pure_drop_rule_falls": sum(drop),
                "start_corner_min_in": round(min(min(e["corner_gap_start_in"]) for e in rows), 3)}
    return out


def by(rnd, key):
    out = {}
    for v in sorted({e[key] for e in rnd}):
        grp = [e for e in rnd if e[key] == v]
        out[str(v)] = lifted_cols(grp) | {
            "terrain_spread_under_toes_in_p50": round(st.median(e["terrain_under_toes_spread_in"] for e in grp), 3),
            "rise_err_in_p50_abs": round(st.median(abs(e["rise_err_in"]) for e in grp), 3)}
    return out


def by_stiffness(rnd):
    """The slop draws by the robot's own stiffness, its legs' geometric mean kv (kN/m). ``held_short``: lifted robots
    with a leg unloaded for over 0.2 s after lift-off, G3's miss or not."""
    kv = [st.geometric_mean(e["slop"]["kv"]) / 1000 for e in rnd]
    out = {}
    for lo, hi in ((1.5, 2.3), (2.3, 4), (4, 9), (9, 16), (16, 25.01)):
        grp = [e for e, k in zip(rnd, kv) if lo <= k < hi]
        if grp:
            short = [e for e in grp if e["lift_off_s"] is not None and e["longest_unloaded_after_liftoff_s"] > 0.2]
            out[f"{lo:g}-{min(hi, 25):g}"] = lifted_cols(grp) | {"held_short": len(short), "held_short_legs_FL_FR_ML_MR_RL_RR": [
                sum(e["longest_unloaded_after_liftoff_leg"] == j for e in short) for j in range(6)]}
    return out


def main():
    out_path, specs = sys.argv[1], sys.argv[2:]
    out = {"what": "P6b: the table rise on the pipeline's terrain (check_rise.py runs)", "runs": {}}
    for spec in specs:
        name, d, *what = spec.split("=", 2)
        r = json.load(open(f"{d}/check.json"))
        rows = r["rows"]
        rnd = [e for e in rows if e["kind"] == "random"]
        falls = [{"env": e["env"], "kind": e["kind"], "level": e.get("level"), "tile": e.get("tile"),
                  "worst_tilt_deg": round(e["worst_abs_roll_pitch_deg"], 1),
                  "corner_gap_min_in": round(e["corner_gap_min_in"], 2), "corner_gap_min_t_s": e.get("corner_gap_min_t_s"),
                  "lift_off_s": e["lift_off_s"], "terrain_spread_under_toes_in": e.get("terrain_under_toes_spread_in")}
                 for e in rows if e["G4_fell"]]
        corners = {}
        for e in rows:
            if e["kind"] == "corner":
                key = f'{e["band"]}:{e["end"]}'
                ok = e["G2_ok"] and not e["G3_unloaded"] and e["six_loaded_top"] and not e["G4_fell"]
                corners[key] = corners.get(key, True) and ok
        terrain = (r.get("scenario") or {}).get("terrain") or {}
        out["runs"][name] = {
            "what": what[0] if what else None, "dir": d, "servo": r["servo"], "slop": r.get("slop") is not None,
            "slop_env": (r.get("slop") or {}).get("env"), "pre_lift_cap": r.get("pre_lift_cap"), "seed": r["seed"],
            "repeats": r["repeats"], "num_envs": r["num_envs"], "levels": terrain.get("levels"),
            "coarse_mm_row9": terrain.get("coarse_mm_row9"), "lowered_mm_p50_max": terrain.get("lowered_mm_p50_max"),
            "teacher": r.get("teacher"), "verdict": r["verdict"], "random": lifted_cols(rnd),
            "corners_passing_all": [sum(corners.values()), len(corners)],
            "g4_all_envs": g4_split(rows), "g4_random": g4_split(rnd),
            "by_level": by(rnd, "level"), "by_tile": by(rnd, "tile"), "falls": falls,
            "by_stiffness_kn_per_m": by_stiffness(rnd) if r.get("slop") else None,
            "toe_xy_drift_mm_max": max(max(e["toe_xy_drift_mm_move_descent_settle"]) for e in rows),
            "toe0_above_terrain_in_min": min(min(e["toe0_above_terrain_in"]) for e in rows),
            "wall_s": r.get("wall_s")}
    json.dump(out, open(out_path, "w"), indent=1)
    for k, v in out["runs"].items():
        g = v["verdict"]
        print(f'{k}: G2 {g["G2"]["share_within_1in"]:.3f} G4 falls {g["G4"]["falls"]} | random {v["random"]}')


if __name__ == "__main__":
    main()
