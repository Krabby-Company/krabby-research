#!/usr/bin/env python3
"""``check_rise.py``'s score of a stand network on robots whose hip pots differ from the ones it was trained on, the front
right knee held as Nick holds it (``--knee-set fr``).

``--hips``: what every hip's pot is. The bands are changed in place, so a seed draws the same robots each time, apart from
the pot.

- ``as_trained``: play 2 / 5 / 8 mm (lowest, most likely, highest), the band before 12-28. It must repeat 12-27's scores.
- ``play_0_2``: play 0 / 1 / 2 mm, as the SLA08s measured on 12-28 have.
- ``h2_pot``: ``as_trained``, with a full-out count of 427 as on the robot's 500 N hip, and the same spread for its size.

``--higher-in``: ask every robot for this much more height than it is scored on (default 0).

  RUN 1200 OUT/<hips>_fr_<seed> score_hips.py --hips HIPS --ckpt CKPT --seed SEED   (RUN: ``../../2026-12-27_p6c_knee_range``)

Writes ``check.json``, which ``../../2026-12-27_p6c_knee_range/scripts/summarize.py`` reads.
"""
import argparse
import importlib.util
import json
import sys
from pathlib import Path

CHECK_RISE = Path(__file__).resolve().parents[2] / "2026-12-18_p6a2_servos_check/scripts/check_rise.py"
TRAINED_PLAY_MM, H2_POT_HI = (2.0, 5.0, 8.0), 427.0

ap = argparse.ArgumentParser()
ap.add_argument("--out", type=Path, required=True)
ap.add_argument("--hips", choices=("as_trained", "play_0_2", "h2_pot"), required=True)
ap.add_argument("--ckpt", type=Path, required=True)
ap.add_argument("--seed", type=int, required=True)
ap.add_argument("--higher-in", type=float, default=0.0)
ap.add_argument("--headless", action="store_true")
args = ap.parse_args()
sys.argv = [str(CHECK_RISE), "--out", str(args.out), "--headless", "--servo", "net", "--ckpt", str(args.ckpt.resolve()),
            "--hip-play-before-12-28", "--knee-set", "fr", "--slop", "--repeats", "4", "--kp", "20", "--unwind-s", "4",
            "--seed", str(args.seed)]
spec = importlib.util.spec_from_file_location("check_rise", CHECK_RISE)
CR = importlib.util.module_from_spec(spec)
sys.modules["check_rise"] = CR
spec.loader.exec_module(CR)

drive, servo_cfg = CR.scoring_driver()          # loads the network against the bands as the code has them
pot, nominal = CR.contract.sim["hip_pot"], CR.contract.nom["hip"]
pot["play_mm"].update(zip(("lo", "centre", "hi"), (0.0, 1.0, 2.0) if args.hips == "play_0_2" else TRAINED_PLAY_MM))
if args.hips == "h2_pot":
    pot["pot_hi"].update({k: H2_POT_HI * pot["pot_hi"][k] / nominal["pot_hi"] for k in ("lo", "centre", "hi")})
    nominal["pot_hi"] = H2_POT_HI               # each hip is calibrated to its own model's ends, near enough
rnd = CR.rise(args.seed, drive, higher_in=args.higher_in)
drawn = [i for i, r in enumerate(CR.ROWS) if r["kind"] == "random"]
truth = {k: CR.contract.truth[k][drawn] for k in ("play", "pot_lo", "pot_hi")}
rand = [e for e in rnd["rows"] if e["kind"] == "random"]
dead_zone = [e for e in rand if "hip_pot_dead_zone" in e["stop_bits"]]
res = {"hips": args.hips, "higher_in": args.higher_in, "servo_cfg": servo_cfg, "knee_set": "fr", "seed": args.seed, "nan_seen": rnd["nan_seen"],
       "bar": None if rnd["nan_seen"] else CR.GATES.bar({args.seed: rnd["rows"]}),
       "dead_zone_robots": {**CR.GATES.counts(dead_zone), "falls": sum(e["G4_fell"] for e in dead_zone)},
       "drawn_min_mean_max": {k: [float(v.min()), float(v.double().mean()), float(v.max())] for k, v in truth.items()},
       "calibration": CR.contract.calibration(drawn[0])["joints"]["1"]["H"], "rows": rnd["rows"]}
(args.out / "check.json").write_text(json.dumps(res, indent=1))
print("SCORE", json.dumps({k: v for k, v in res.items() if k != "rows"}), flush=True)
CR.env.close()
CR.app.close()
