#!/usr/bin/env python3
"""``score_hips.py``'s runs against 12-27's scores of the same random robots, robot by robot: who is within 1 in, who falls,
who stops on a hip pot in its dead zone, how far from the asked height they stand, and how much lower than on 12-27. Also how many would be
within 1 in if every robot stood 0.24 or 0.48 in higher: arithmetic on these heights, not a run. ``play_0_2_higher`` is the run that asked for
0.24 in more; it is also compared with ``play_0_2``.

  python compare.py OUT_JSON RUNS_DIR BASELINE_DIR    (BASELINE_DIR: 12-27's, with trained_fr_<seed>/check.json)
"""
import json
import statistics as st
import sys
from pathlib import Path

SEEDS, HIGHER_IN, MOST_RISE_IN = (4242, 4243, 4244), (0.24, 0.48), 4.0     # the most training asked for


def random_rows(path: Path) -> list:
    return [e for e in json.loads((path / "check.json").read_text())["rows"] if e["kind"] == "random"]


def err_in(rows: list) -> list:
    return [e["rise_err_in"] for e in rows if not e["never_lifted"]]


def if_higher(rows: dict) -> dict:
    return {str(up): {"within_1in": [sum(abs(v + up) <= 1.0 for v in err_in(r)) for r in rows.values()],
                      "over_1in_high": sum(v + up > 1.0 for r in rows.values() for v in err_in(r))} for up in HIGHER_IN}


runs, base_dir = Path(sys.argv[2]), Path(sys.argv[3])
base = {s: random_rows(base_dir / f"trained_fr_{s}") for s in SEEDS}
out = {}
for hips in ("as_trained", "h2_pot", "play_0_2", "play_0_2_higher"):
    seeds = [s for s in SEEDS if (runs / f"{hips}_fr_{s}").is_dir()]
    new = {s: random_rows(runs / f"{hips}_fr_{s}") for s in seeds}
    pairs = [(a, b) for s in seeds for a, b in zip(base[s], new[s], strict=True)]
    assert all(a["env"] == b["env"] and a["mass_kg"] == b["mass_kg"] for a, b in pairs)
    lower = [a["rise_err_in"] - b["rise_err_in"] for a, b in pairs if not a["never_lifted"] and not b["never_lifted"]]
    out[hips] = {
        "seeds": seeds, "identical_rows": sum(a == b for a, b in pairs), "robots": len(pairs),
        "within_1in": [sum(e["G2_ok"] for e in new[s]) for s in seeds], "within_1in_12_27": [sum(e["G2_ok"] for e in base[s]) for s in seeds],
        "lost": sum(a["G2_ok"] and not b["G2_ok"] for a, b in pairs), "gained": sum(b["G2_ok"] and not a["G2_ok"] for a, b in pairs),
        "over_1in_low": sum(not b["never_lifted"] and b["rise_err_in"] < -1.0 for _, b in pairs),
        "over_1in_high": sum(not b["never_lifted"] and b["rise_err_in"] > 1.0 for _, b in pairs),
        "falls": sum(b["G4_fell"] for _, b in pairs), "falls_12_27": sum(a["G4_fell"] for a, _ in pairs),
        "dead_zone": sum("hip_pot_dead_zone" in b["stop_bits"] for _, b in pairs),
        "dead_zone_12_27": sum("hip_pot_dead_zone" in a["stop_bits"] for a, _ in pairs),
        "mean_play_mm": round(st.mean(p for _, b in pairs for p in b["contract_truth"]["play"]), 2),
        "off_asked_height_in": {"mean": round(st.mean(err_in([b for _, b in pairs])), 3), "mean_12_27": round(st.mean(err_in([a for a, _ in pairs])), 3)},
        "stands_lower_in": {"mean": round(st.mean(lower), 3), "share": round(sum(d > 0 for d in lower) / len(lower), 3)},
        "if_higher_by_in": if_higher(new)}
    if hips == "play_0_2_higher":
        pairs = [(a, b) for s in seeds for a, b in zip(random_rows(runs / f"play_0_2_fr_{s}"), new[s], strict=True)]
        past = [b for _, b in pairs if b["rise_in"] + HIGHER_IN[0] > MOST_RISE_IN]
        out[hips]["against_play_0_2"] = {
            "lost": sum(a["G2_ok"] and not b["G2_ok"] for a, b in pairs), "gained": sum(b["G2_ok"] and not a["G2_ok"] for a, b in pairs),
            "stands_higher_in": round(st.mean(b["rise_err_in"] - a["rise_err_in"] for a, b in pairs if not a["never_lifted"] and not b["never_lifted"]), 3)}
        out[hips]["asked_past_training"] = {"robots": len(past), "within_1in": sum(e["G2_ok"] for e in past), "falls": sum(e["G4_fell"] for e in past)}
    print(hips, json.dumps(out[hips]))
out["12_27_if_higher_by_in"] = if_higher(base)
Path(sys.argv[1]).write_text(json.dumps(out, indent=1) + "\n")
