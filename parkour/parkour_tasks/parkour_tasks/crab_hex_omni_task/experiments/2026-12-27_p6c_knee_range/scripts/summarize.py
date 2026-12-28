#!/usr/bin/env python3
"""``run_scores.sh``'s runs against Nick's bar (``check_gates.bar``), one entry per driver and robot set, and what is
measured beside it: how often the duties reverse in the hold, the knees that reach their lower limit, and the robots with
a weak knee (under 300 N) on their own.

  python summarize.py OUT_JSON RUNS_DIR...
"""
import importlib.util
import json
import statistics
import sys
from pathlib import Path

EXPS = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("check_gates", EXPS / "2026-12-18_p6a2_servos_check/scripts/check_gates.py")
gates = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gates)
WEAK_KNEE_N = 300.0

runs = {}
for folder in sys.argv[2:]:
    for path in sorted(Path(folder).glob("*/check.json")):
        d = json.loads(path.read_text())
        driver, knee_set, seed = path.parent.name.rsplit("_", 2)
        assert (d["knee_set"], d["seed"]) == (knee_set, int(seed)), path
        assert not d["nan_seen"], path
        runs.setdefault(f"{driver}, {knee_set}", {})[int(seed)] = d["rows"]
out = {}
for name, seeds in runs.items():
    rand = [e for rows in seeds.values() for e in rows if e["kind"] == "random"]
    weak = [e for e in rand if e["knee_stall_min_n"] < WEAK_KNEE_N]
    out[name] = {
        "bar": gates.bar(seeds),
        "reversals_per_s_median": statistics.median(e["hold_reversals_per_s"] for e in rand if e["rocking"]),
        "a_knee_at_its_lower_limit": {kind: sum(min(e["knee_lower_limit_margin_mm"]) <= 0.0 for rows in seeds.values()
                                                for e in rows if (e["kind"] == "random") == (kind == "random"))
                                      for kind in ("random", "controlled")},
        "weak_knee_robots": {**gates.counts(weak), "falls": sum(e["G4_fell"] for e in weak)}}
    b = out[name]["bar"]
    print(f"{name:14s} {'PASS' if b['pass'] else 'MISS' if b['pass'] is False else 'incomplete'}  falls {b['falls']} "
          f"(past 15 deg {b['past_15deg']})  within 1 in "
          f"{' / '.join(str(v['lifted_within_1in']) for v in b['seeds'].values())}  unloaded "
          f"{' / '.join(str(v['unloaded']) for v in b['seeds'].values())}  never lifted "
          f"{' / '.join(str(v['never_lifted']) for v in b['seeds'].values())}")
Path(sys.argv[1]).write_text(json.dumps(out, indent=1) + "\n")
