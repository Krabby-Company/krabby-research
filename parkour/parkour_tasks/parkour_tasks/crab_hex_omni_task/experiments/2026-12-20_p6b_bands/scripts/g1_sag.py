"""P6b PR 4, G1's legs' give: the slop bands' standing sag at 128-159.3 kg against the old-board lowerings (CPU).

  python g1_sag.py [OUT.json]        (default results/g1/g1_sag.json)

The ensemble is PR 2's (``band_stats.py``: the training draw code, a level body on flat ground, each leg's lash taken up
and then its spring, at the step-6 pose's stiffness; no toe drop, creep or friction), on this tree's slop bands. The
lowerings are the ten step-6 table lowerings on record (``stand_drive``'s run JSONs, ``step6``: each toe's paper pinned at
a table height, then the belly's paper free), read by tape to the table top, so the lift table's sink under load is in
the readings (Nick, 12-20). A leg's give is its pin less the belly-free height. Run 7 (11-30 14:04) is left out (its
belly freed 0-0.5 in under its pins). Each reading is +-0.5-1 in (the table's handle moves in steps of about that), and
the tool's abort line (``BELLY_LIMIT_IN``: the belly frees within 1.5 in of the last pin) caps the last toe's reading at
1.5 in. Pass: the pooled 1.5 in per leg inside the ensemble's p5-p95. Nothing is fitted to the lowerings.
"""
import hashlib
import importlib.util
import json
import os
import sys
from pathlib import Path

os.environ.setdefault("KRABBY_LEG_GEOMETRY", "hw_2026_11_24_sla08")
import torch  # noqa: E402

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("_g1_band_stats", HERE / "band_stats.py")
BS = importlib.util.module_from_spec(spec)
spec.loader.exec_module(BS)

#: ``standdrive-<stamp>.json``'s ``step6``: pins (in), belly free (in), and the JSON's sha256 (first 16) as read on
#: 2026-12-21 from the sn3 data bundle (``~/krabby/sn3-data/bundle/raw/runs/``; not in the repo).
LOWERINGS = {
    "20261130-140421": ({"FL": 26.5, "ML": 26.0, "RL": 26.0, "FR": 26.0, "MR": 26.0, "RR": 26.0}, 26.0, "7c7ddc6106bfcafa"),
    "20261130-143045": ({"FL": 25.5, "FR": 24.5, "ML": 24.0, "RL": 24.0, "MR": 24.0, "RR": 24.0}, 22.5, "1660bdbb62b5ed34"),
    "20261130-213713": ({"FL": 25.5, "FR": 25.0, "RR": 24.75, "ML": 23.5, "RL": 23.5, "MR": 23.5}, 23.25, "68969ec40597d387"),
    "20261130-220807": ({"FL": 25.0, "FR": 25.0, "ML": 23.5, "RL": 23.5, "MR": 23.5, "RR": 23.5}, 23.0, "8c7e8d04d52207cb"),
    "20261202-134828": ({"ML": 27.0, "FL": 26.5, "RL": 26.25, "FR": 26.25, "RR": 26.25, "MR": 25.5}, 24.0, "7353d84eb5433124"),
    "20261202-171451": ({"FL": 24.0, "ML": 24.0, "RL": 24.0, "FR": 24.0, "MR": 24.0, "RR": 24.0}, 22.5, "5409f231842fd7c8"),
    "20261205-115607": ({"FL": 24.0, "ML": 24.0, "RL": 24.0, "FR": 24.0, "MR": 24.0, "RR": 24.0}, 22.5, "947e54a20fd0308c"),
    "20261205-121836": ({"FL": 24.0, "ML": 24.0, "RL": 24.0, "FR": 24.0, "MR": 24.0, "RR": 24.0}, 22.5, "d02b26be214828e5"),
    "20261206-145752": ({"FL": 23.5, "ML": 23.5, "RL": 23.5, "FR": 23.5, "MR": 23.5, "RR": 23.5}, 22.0, "e4d6944ff08665a6"),
    "20261207-095008": ({"FL": 23.5, "ML": 23.5, "RL": 23.5, "FR": 23.5, "MR": 23.5, "RR": 23.5}, 22.0, "b6766ea98124e809"),
}
LEFT_OUT = {"20261130-140421": "run 7: the belly freed 0-0.5 in under its pins (left out by the plan)"}
BELLY_LIMIT_IN = 1.5
BUNDLE = Path.home() / "krabby" / "sn3-data" / "bundle" / "raw" / "runs"


def check_sources() -> dict:
    """Each lowering's JSON, where the bundle is on this machine: its sha256 and step6 against the table above."""
    out = {}
    for stamp, (pins, free, sha) in LOWERINGS.items():
        path = BUNDLE / f"standdrive-{stamp}" / f"standdrive-{stamp}.json"
        if not path.is_file():
            out[stamp] = "not on this machine"
            continue
        s6 = json.loads(path.read_text())["step6"]
        same = hashlib.sha256(path.read_bytes()).hexdigest()[:16] == sha and s6["pins"] == pins and s6["belly_free"] == free
        out[stamp] = "matches" if same else "DIFFERS"
    return out


def pct_of(x: torch.Tensor, v: float) -> float:
    return round(100.0 * float((x < v).double().mean()), 1)


def main():
    out_path = Path(sys.argv[1]) if len(sys.argv) > 1 else HERE.parent / "results" / "g1" / "g1_sag.json"
    d, lash = BS.draws(BS.BT.SLOP_ENV)
    kv = d["kv"].double()
    g = torch.Generator().manual_seed(BS.SEED)
    mass = 128.0 + 31.3 * torch.rand(BS.N, generator=g, dtype=torch.float64)
    s = BS.sag(kv, lash, mass) * 1000 / BS.IN
    springs = BS.sag(kv, 0 * lash, mass) * 1000 / BS.IN
    p5, p50, p95 = BS.pct(s)
    rows, pooled = [], []
    for stamp, (pins, free, _sha) in LOWERINGS.items():
        give = {leg: round(pin - free, 2) for leg, pin in pins.items()}
        mean = sum(give.values()) / 6.0
        at_line = abs(min(pins.values()) - free - BELLY_LIMIT_IN) < 1e-9
        row = {"lowering": stamp, "per_leg_give_in": give, "mean_in": round(mean, 2), "belly_at_the_abort_line": at_line,
               "interval_in": {"+-0.5": [round(mean - 0.5, 2), round(mean + 0.5, 2)],
                               "+-1": [round(mean - 1.0, 2), round(mean + 1.0, 2)]},
               "percentile_of_mean": pct_of(s, mean),
               "percentile_of_interval": {"+-0.5": [pct_of(s, mean - 0.5), pct_of(s, mean + 0.5)],
                                          "+-1": [pct_of(s, mean - 1.0), pct_of(s, mean + 1.0)]},
               "left_out": LEFT_OUT.get(stamp)}
        if stamp not in LEFT_OUT:
            pooled.append(mean)
        rows.append(row)
    pooled_mean = sum(pooled) / len(pooled)
    out = {"what": " ".join(__doc__.split("\n\n")[0].split()), "n": BS.N, "seed": BS.SEED, "slop_env": BS.BT.SLOP_ENV,
           "mass_kg": [128.0, 159.3],
           "sag_in_p5_p50_p95": [p5, p50, p95], "springs_only_in_p5_p50_p95": BS.pct(springs),
           "pooled": {"lowerings": len(pooled), "mean_in": round(pooled_mean, 3), "pooled_1p5_in_percentile": pct_of(s, 1.5),
                      "pass": bool(p5 <= 1.5 <= p95), "rule": "the pooled 1.5 in per leg inside the ensemble's p5-p95"},
           "lowerings": rows, "sources": check_sources(), "belly_limit_in": BELLY_LIMIT_IN}
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(out, indent=1) + "\n")
    print(f"ensemble sag p5/p50/p95 {p5}/{p50}/{p95} in (springs {BS.pct(springs)}); pooled {pooled_mean:.3f} in over "
          f"{len(pooled)} lowerings; 1.5 in at p{pct_of(s, 1.5)} -> {'pass' if out['pooled']['pass'] else 'FAIL'}")
    for r in rows:
        print(f"  {r['lowering']}: mean {r['mean_in']} in (+-0.5: {r['interval_in']['+-0.5']}, p{r['percentile_of_interval']['+-0.5']}; "
              f"+-1: {r['interval_in']['+-1']}), at the line {r['belly_at_the_abort_line']}, p{r['percentile_of_mean']}"
              + (f"  LEFT OUT: {r['left_out']}" if r["left_out"] else ""))
    print("sources:", out["sources"])


if __name__ == "__main__":
    main()
