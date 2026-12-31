#!/usr/bin/env python3
"""Step 4: a teacher walks a terrain with its true ground scan, or with a scan that says the ground is flat.

  walk_scan.py --scan true|flat --teacher record|rough --terrain ledge_down|pits|slopes|flat --out DIR --seed N   (Isaac's python)

The rough-terrain campaign's own rows (difficulty 0.3 to 0.6, 100 walks of 80 s), through the evaluation harness. Each
teacher walks on the robot model it was trained on. ``flat`` as the terrain is the check that the swap itself is harmless.

The flat scan: the 108 true scan columns (89 to 196) all read what the ground under the body reads, the mean of the rays
within 0.6 m of its centre. So it follows the body's height, as on a real flat floor, and hides everything ahead. The
harness's own slice called "scan" also holds actions, contacts and the body's speed, so it isn't used here.

``DIR/result.json``: per walk, finished the schedule, and got as far from the start as the terrain's crossing distance.
"""
import argparse
import json
import os
import shutil
import sys
from pathlib import Path

import numpy as np
import yaml

HERE = Path(__file__).resolve()
OMNI = HERE.parents[3]
HARNESS = OMNI.parent / "crab_hex_forward_task/scripts/eval_crab_hex_gait.py"
ROUGH = OMNI / "experiments/2026-11-10_rough_terrain/manifests"
RECORD_PLANT = {"KRABBY_PLANT": "A15+B_hw1124", "KRABBY_HEX_SPAWN_Z": "0.940", "KRABBY_HIP_ACTUATOR": "yh8_500",
                "KRABBY_LEG_GEOMETRY": "hw_2026_11_24"}          # H19/envs/p3c.field_hard.env, against the rough rows' file
ROUGH_PLANT = {"KRABBY_PLANT": "A15+B_350lb"}                   # trained before the body was corrected from 350 to 194 lb on 2026-11-16
TEACHERS = {"record": ("policy/h19_10_p3c_rodspeed_dr/model_31990.pt", RECORD_PLANT), "rough": ("policy/rt_11_p3b_rough/model_29500.pt", ROUGH_PLANT)}
SCAN, NX, NY, RES, SIZE, UNDER_M = slice(89, 197), 9, 12, 0.3, (2.4, 3.4), 0.6

ap = argparse.ArgumentParser()
ap.add_argument("--scan", choices=("true", "flat"), required=True)
ap.add_argument("--teacher", choices=tuple(TEACHERS), required=True)
ap.add_argument("--terrain", choices=("ledge_down", "pits", "slopes", "flat"), required=True)
ap.add_argument("--out", type=Path, required=True)
ap.add_argument("--seed", type=int, required=True)
ap.add_argument("--episodes", type=int, default=100)
ap.add_argument("--headless", action="store_true")
args = ap.parse_args()

rows = yaml.safe_load((ROUGH / "scenarios_rt.yaml").read_text())
kind = "slopes" if args.terrain == "flat" else args.terrain
row = next(s for s in rows["scenarios"] if s["id"] == f"rt_{kind}_b2__omni")
if args.terrain == "flat":
    row["env"].update(KRABBY_SITE_MIX="flat=20")
cross_m = json.loads((ROUGH / "rows_rt.json").read_text())["cross_r"][kind]
ckpt, plant = TEACHERS[args.teacher]
args.out.mkdir(parents=True, exist_ok=True)
manifest = args.out / "row.yaml"
manifest.write_text(yaml.safe_dump({**rows, "scenarios": [row]}, sort_keys=False))

for key in [k for k in os.environ if k.startswith("KRABBY_")]:
    del os.environ[key]
for line in (ROUGH / "envs/rt_kind_eval.env").read_text().splitlines():
    if line.startswith("KRABBY_"):
        os.environ.update([line.split("=", 1)])
os.environ.update(plant)

ix, iy = np.meshgrid(np.arange(NX), np.arange(NY), indexing="xy")      # the scan's own order: x runs fastest
under = np.hypot(-SIZE[0] / 2 + RES * ix, -SIZE[1] / 2 + RES * iy).reshape(-1) <= UNDER_M
seen = {"ticks": 0, "changed": 0.0}


def scan(obs):
    if args.scan == "true":
        return obs
    out = obs.clone()
    flat = obs[:, SCAN][:, under].mean(1, keepdim=True)
    out[:, SCAN] = flat
    seen["ticks"] += 1
    seen["changed"] += float((obs[:, SCAN] - flat).abs().mean())
    return out


text = HARNESS.read_text()
act = "                    actions = policy(obs, hist_encoding=True)\n\n                buf[\"obs_cmd_vx\"]"
assert text.count(act) == 1, "the harness changed: the scan can't be swapped"
text = text.replace(act, act.replace("policy(obs,", "policy(SCAN_SWAP(obs),"))
end = "    print(R.summary_text(run_meta, episode_metrics), flush=True)\n\n    if args_cli.plot"
assert text.count(end) == 1, "the harness changed: its result can't be scored"
text = text.replace(end, end.replace("\n\n", "\n    SCORE(run_dir)\n\n"))
sys.argv = [str(HARNESS), "--headless", "--manifest", str(manifest.resolve()), "--scenario", row["id"], "--env-seed", str(args.seed),
            "--episodes", str(args.episodes), "--checkpoint", str(OMNI / ckpt), "--save-raw", "--no-plot", "--output-root", str(args.out.resolve()),
            "--task", "Isaac-Crab-Hex-Omni-Student-Play-v0", "--policy-role", "teacher"]


def score(stamp):
    sys.path.insert(0, str(OMNI / "experiments/2026-11-10_rough_terrain/scripts"))
    import readout                                                       # the campaign's own rule for finished and crossed

    t = readout.episode_table(Path(stamp), cross_m)
    ids = sorted(t["completion"])
    out = {"scan": args.scan, "teacher": args.teacher, "terrain": args.terrain, "seed": args.seed, "cross_m": cross_m, "walks": len(ids),
           "finished": [bool(t["completion"][i]) for i in ids], "crossed": [bool(t["crossed"][i]) for i in ids], "swapped_ticks": seen["ticks"],
           "mean_change": seen["changed"] / max(1, seen["ticks"]), "stamp": str(stamp)}
    both = [a and b for a, b in zip(out["finished"], out["crossed"])]
    print("SCORED", {k: out[k] for k in ("scan", "teacher", "terrain", "seed", "walks", "swapped_ticks")}, "mean change", round(out["mean_change"], 3),
          "finished", np.mean(out["finished"]), "finished and crossed", np.mean(both), flush=True)
    (args.out / "result.json").write_text(json.dumps(out) + "\n")
    if args.seed != 1:                                                    # 230 MB a run; seed 1's stay, to check the scoring against
        shutil.rmtree(Path(stamp) / "raw")


exec(compile(text, str(HARNESS), "exec"), {"__name__": "__main__", "__file__": str(HARNESS), "SCAN_SWAP": scan, "SCORE": score})
