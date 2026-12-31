#!/usr/bin/env python3
"""Step 2's result from ``drift.py``'s runs, by the plan's rule:  drift_read.py RUNS_DIR OUT.json

Drift: the median, over the 704 set-point robots, of how far each one sinks between two times into the hold (in, down is
positive). ``slow`` and ``kept`` must be the same to 20 s; ``removed`` is the share of ``slow``'s 30-60 s drift that ``kept`` lacks."""
import json
import statistics
import sys
from pathlib import Path

runs, out, res = Path(sys.argv[1]), Path(sys.argv[2]), {}
for seed in ("4245", "4246"):
    r = {}
    for arm in ("as_is", "slow", "kept"):
        d = json.loads((runs / f"{arm}_{seed}/checks.json").read_text())
        assert str(d["seed"]) == seed and d["hold_s"] == 60 and not d["nan_seen"], (arm, seed)
        err = {k: [c["height_err_in"] for c in d["checks"] if (c["kind"] == "random") == (k == "varied")] for k in ("set", "varied")}
        sink = lambda e, a, b: round(statistics.median(x[a] - x[b] for x in e), 3)
        r[arm] = {"set_drift_30_60_in": sink(err["set"], "30", "60"), "set_drift_5_60_in": sink(err["set"], "5", "60"),
                  "set_median_in": {t: round(statistics.median(x[t] for x in err["set"]), 3) for t in err["set"][0]},
                  "varied_drift_30_60_in": sink(err["varied"], "30", "60"),
                  "varied_within_1in": {t: sum(abs(x[t]) <= 1 for x in err["varied"]) for t in ("5", "30", "60")},
                  "falls": sum(bool(x["G4_fell"]) for x in d["rows"])}
        r[arm + "_err"] = err
    r["largest_difference_slow_kept_to_20s_in"] = max(abs(a[t] - b[t]) for k in ("set", "varied") for a, b in zip(r["slow_err"][k], r["kept_err"][k])
                                                       for t in ("5", "10", "15", "20"))
    for arm in ("as_is", "slow", "kept"):
        del r[arm + "_err"]
    r["removed"] = round(1 - r["kept"]["set_drift_30_60_in"] / r["slow"]["set_drift_30_60_in"], 3)
    res[seed] = r
removed = [res[s]["removed"] for s in res]
res["verdict"] = {"wiring_ok": all(res[s]["largest_difference_slow_kept_to_20s_in"] < 0.01 for s in ("4245", "4246")),
                  "running_out": "the main cause of the later drift" if min(removed) >= 0.5 else "not the cause" if max(removed) < 0.25 else "undecided",
                  "constant_sliding_was_the_cause": all(res[s]["slow"]["set_drift_5_60_in"] < 0.15 for s in ("4245", "4246"))}
out.parent.mkdir(parents=True, exist_ok=True)
out.write_text(json.dumps(res, indent=1) + "\n")
print(json.dumps(res, indent=1))
