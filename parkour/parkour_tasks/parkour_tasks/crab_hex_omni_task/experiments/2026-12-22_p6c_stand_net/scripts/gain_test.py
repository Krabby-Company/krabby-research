#!/usr/bin/env python3
"""P6c PR 1's gain test: is a gentler teacher than 35/s worth copying? Reads ``check_rise.py``'s ``check.json`` files.

  gain_test.py --out gain_test.json RUN_DIR...      each a run of check_rise.py --servo priv --slop --repeats 4 with
                                                    its own --kp, --rods, --seed and --hold-s

**Reversals** (fixed before any run): for each random robot that lifted, the sign changes of the commanded duty over the
powered hold, zeros skipped, summed over the 12 hips and knees, divided by the hold's length (``hold_reversals_per_s``).
A gentler gain is compared with 35 over the robots that lifted at both.

**The rule** (P6c-PLAN.md, PR 1). 35 stays unless a gentler gain passes both parts:
1. on the contract's rods, seed 4245: at least a third fewer reversals (the mean over robots), at most 2 more falls;
2. on the true rods, seeds 4242-4244: it meets the bar (``check_gates.bar``), with at most 5 fewer robots per seed lifted
   and within 1 in than 35; and in the 15 s hold no robot swings over 5 deg (every robot that lifted, the corner rows'
   softest legs included) and no more random robots end with a belly corner on the table than at 35.
"""
import argparse
import importlib.util
import json
import statistics
from pathlib import Path

GATES_PY = Path(__file__).resolve().parents[2] / "2026-12-18_p6a2_servos_check/scripts/check_gates.py"
_spec = importlib.util.spec_from_file_location("_gain_gates", GATES_PY)
GATES = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(GATES)
SEEDS = (4242, 4243, 4244)


def load(run: Path) -> dict:
    d = json.loads((run / "check.json").read_text())
    return {"kp": d["servo_cfg"]["kp_per_s"], "rods": d["servo_cfg"]["rods"], "seed": d["seed"],
            "hold_s": d["scenario"]["t_end_s"], "rows": d["rows"]}


def reversals(r: dict) -> dict:
    return {e["env"]: e["hold_reversals_per_s"] for e in r["rows"] if e["kind"] == "random" and e["rocking"]}


def summary(r: dict) -> dict:
    b = GATES.bar({r["seed"]: r["rows"]})
    rev = list(reversals(r).values())
    lifted = [e for e in r["rows"] if e["rocking"]]
    softest = [e["rocking"]["swing_deg"] for e in lifted if e["band"] == "slop.kv" and e["end"] == "lo"]
    return {"kp": r["kp"], "rods": r["rods"], "seed": r["seed"], "hold_s": r["hold_s"], **b["seeds"][r["seed"]],
            "falls": b["falls"], "falls_by_kind": b["falls_by_kind"], "past_15deg": b["past_15deg"],
            "fell": [e for _, e, _ in b["fell"]], "lifted": len(rev), "reversals_per_s_mean": statistics.mean(rev),
            "reversals_per_s_median": statistics.median(rev),
            "largest_swing_deg": {k: max(e["rocking"]["swing_deg"] for e in lifted if e["kind"] == k)
                                  for k in ("random", "corner", "centre", "mount")},
            "softest_legs_swing_deg": softest,
            "swing_over_5deg": [[e["env"], e["kind"], e["rocking"]["swing_deg"]] for e in lifted
                                if e["rocking"]["swing_deg"] > 5.0],
            "corner_on_table": [[e["env"], e["kind"], e["rocking"]["end_tilt_deg"]] for e in lifted
                                if e["rocking"]["corner_on_table"]]}


def compare(ref: dict, gentle: dict) -> dict:
    """``gentle`` against ``ref`` (35/s) on the same rods, seed and hold, over the robots that lifted at both."""
    a, b = reversals(ref), reversals(gentle)
    both = sorted(set(a) & set(b))
    a, b = [a[i] for i in both], [b[i] for i in both]
    falls = [GATES.bar({r["seed"]: r["rows"]})["falls"] for r in (ref, gentle)]
    return {"kp": gentle["kp"], "rods": gentle["rods"], "seed": gentle["seed"], "hold_s": gentle["hold_s"],
            "robots": len(both), "mean": [statistics.mean(a), statistics.mean(b)],
            "median": [statistics.median(a), statistics.median(b)], "falls": falls,
            "mean_ratio": statistics.mean(b) / statistics.mean(a)}


def second_part(kp: float, at) -> dict | None:
    """The rule's second part for ``kp``; ``at(kp, seed, hold_s)`` is a run on the true rods, or None."""
    short, long = ([[at(k, s, h) for s in SEEDS] for k in (kp, 35.0)] for h in (5.0, 15.0))
    if not all(r for pair in (short, long) for runs in pair for r in runs):
        return None
    bar = GATES.bar({r["seed"]: r["rows"] for r in short[0]})
    within = [[GATES.bar({r["seed"]: r["rows"]})["seeds"][r["seed"]]["lifted_within_1in"] for r in runs] for runs in short]
    swings = [[r["seed"], *x] for r in long[0] for x in summary(r)["swing_over_5deg"]]
    corners = [[[r["seed"], *x] for r in runs for x in summary(r)["corner_on_table"] if x[1] == "random"] for runs in long]
    out = {"kp": kp, "bar": bar, "lifted_within_1in": within, "at_most_5_fewer": all(b - a <= 5 for a, b in zip(*within)),
           "swing_over_5deg": swings, "corner_on_table": corners, "no_more_corners": len(corners[0]) <= len(corners[1])}
    out["passes"] = bar["pass"] and out["at_most_5_fewer"] and not swings and out["no_more_corners"]
    return out


ap = argparse.ArgumentParser()
ap.add_argument("--out", required=True)
ap.add_argument("runs", nargs="+", type=Path)
args = ap.parse_args()
runs = sorted((load(r) for r in args.runs), key=lambda r: (r["seed"], r["hold_s"], r["rods"], -r["kp"]))
key = {(r["kp"], r["rods"], r["seed"], r["hold_s"]): r for r in runs}
out = {"runs": [summary(r) for r in runs], "against_35": [], "second_part": []}
for (kp, rods, seed, hold_s), r in key.items():
    if kp != 35.0 and (35.0, rods, seed, hold_s) in key:
        c = compare(key[35.0, rods, seed, hold_s], r)
        if (rods, seed, hold_s) == ("contract", 4245, 5.0):
            c["passes_first_part"] = c["mean_ratio"] <= 2.0 / 3.0 and c["falls"][1] - c["falls"][0] <= 2
        out["against_35"].append(c)
for kp in sorted({r["kp"] for r in runs} - {35.0}, reverse=True):
    part = second_part(kp, lambda k, s, h: key.get((k, "true", s, h)))
    if part:
        out["second_part"].append(part)
Path(args.out).write_text(json.dumps(out, indent=1) + "\n")
for group in out.values():
    for r in group:
        print({k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items()})
