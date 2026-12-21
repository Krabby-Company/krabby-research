#!/usr/bin/env python3
"""SLA08 slop PR: #45's two load-loop acceptance checks, re-run on soft legs at slop's stiffness corners.

#45 (P6a2 PR B) stabilised the duty law's load loop: each rod's load is read from the joint PD's applied torque, and
the law solves its speed with the PD's damping term. Slop replaces those joint gains with soft series springs
(``SlopDR.joint_gains``: k from kv and ratio, d from zeta), so the loop changes. Same plant and mode as #45's runs
(``A15+B_hw1124_sla08``, ``KRABBY_ACTION_MODE=duty``, no pins, no contract), 64 envs, slop armed at four corners
(kv 2500 and 10000 N/m x ratio 1/3 and 3, zeta 0.1 on every joint; no play, yaw, home or toe), every hip law call
traced per substep:

* (a) envs 0-15 (four per corner), the law at its prior centre, duty cap 1, no delay: 1.5 s at duty 0, then all six
  hips at +1 (two envs per corner) or +0.4 (two) for 3 s, knees at 0. Settles = no substep sign flip of the read
  load, no assisting read, no current step over 3 A, and over the drive's last 1 s the read steady (substep change)
  and the law's speed the line's.
* (b) envs 16-63 (twelve per corner), the law's own draws, duty 0 throughout (4.5 s); the odd envs have every hip's
  creep forced onto 2e-5..5e-5 m/s/N (#45's D2 case). No chatter = no hip pegged above 5 kN, none whose law speed
  is over 50 mm/s on more than half the substeps of the last 1 s, no robot sinking more than 10 mm.

Terminations are off (a 60 s time-out only, as ``check_rise.py``'s), so no robot resets mid-trace. (b) also records
#45's creep cross-check over 2.5-4.5 s: the hip creep the law predicts at the read load beside the body's sink rate.

Writes ``load_loop.json`` (per corner and group). Run under the shared GPU lock:
  python slop_load_loop.py --out DIR --headless
"""
import h5py  # noqa: F401
import argparse
import importlib.util
import json
import math
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
EXPS = HERE.parent.parent
REPO = EXPS.parents[4]
PARKOUR = REPO / "parkour"
SHARED = "/home/nickmagus/krabby/krabby-research/"
EVAL_ENV = EXPS / "2026-11-25_hw1124_full_retrain/results/H19/bake/student_play_hw1124.env"
TASK = "Isaac-Crab-Hex-Omni-Walk-Play-v0"
CORNERS = [(2500.0, 1 / 3), (2500.0, 3.0), (10000.0, 1 / 3), (10000.0, 3.0)]
ZETA = 0.1
T_HOLD_S, T_DRIVE_S = 1.5, 3.0

for k in [k for k in os.environ if k.startswith(("KRABBY_", "SH_", "SN_", "P2_", "RT_", "RSD_", "TP_", "HWC_"))]:
    del os.environ[k]
want = {}
for ln in EVAL_ENV.read_text().splitlines():
    ln = ln.strip()
    if ln and not ln.startswith("#"):
        k, v = ln.split("=", 1)
        want[k] = v
want.pop("KRABBY_HIP_ACTUATOR", None)
want.update({"KRABBY_PLANT": "A15+B_hw1124_sla08", "KRABBY_LEG_GEOMETRY": "hw_2026_11_24_sla08",
             "KRABBY_HEX_SPAWN_Z": "0.964",
             "KRABBY_HEX_USD_PATH": str(REPO / "assets/variants/crab_simple__splay15_axis2p5in_body194lb_hw1124sla08.usda"),
             "KRABBY_ACTION_MODE": "duty", "KRABBY_DR_SLOP_KV": "2500:10000", "KRABBY_DR_SLOP_RATIO": f"{1 / 3!r}:3",
             "KRABBY_DR_SLOP_ZETA": f"{ZETA}:{ZETA}"})
os.environ.update(want)
dropped = [p for p in sys.path if p.startswith(SHARED)]
for p in dropped:
    sys.path.remove(p)
for p in (str(PARKOUR), str(PARKOUR / "parkour_tasks")):
    while p in sys.path:
        sys.path.remove(p)
    sys.path.insert(0, p)

ap = argparse.ArgumentParser()
ap.add_argument("--out", required=True)
ap.add_argument("--seed", type=int, default=4242)
from isaaclab.app import AppLauncher  # noqa: E402

AppLauncher.add_app_launcher_args(ap)
args = ap.parse_args()
app = AppLauncher(args).app

import gymnasium as gym  # noqa: E402
import numpy as np  # noqa: E402
import torch  # noqa: E402
import isaaclab_tasks  # noqa: E402,F401
import parkour_tasks  # noqa: E402,F401
from isaaclab_tasks.utils import parse_env_cfg  # noqa: E402
from isaaclab_tasks.utils.parse_cfg import load_cfg_from_registry  # noqa: E402
from scripts.rsl_rl.vecenv_wrapper import ParkourRslRlVecEnvWrapper  # noqa: E402
from parkour_tasks.crab_hex_forward_task.mdp import duty_actuator as da  # noqa: E402
from parkour_tasks.crab_hex_forward_task.mdp import parkour_actions, slop_dr  # noqa: E402

imported = {n: str(Path(m.__file__).resolve()) for n, m in (("parkour_actions", parkour_actions),
                                                            ("duty_actuator", da), ("slop_dr", slop_dr))}
print("IMPORTED", imported, flush=True)
assert all(v.startswith(str(REPO) + "/") for v in imported.values()), imported
out = Path(args.out)
out.mkdir(parents=True, exist_ok=True)

N = 64
torch.manual_seed(args.seed)
np.random.seed(args.seed)
env_cfg = parse_env_cfg(TASK, device=args.device, num_envs=N, use_fabric=True)
env_cfg.seed = args.seed
# terminations off, as check_rise.py's (sn3_kit.compose): a long time-out only, so no robot resets mid-trace
from isaaclab.envs.mdp import time_out as il_time_out  # noqa: E402
from isaaclab.managers import TerminationTermCfg  # noqa: E402

for _name in list(vars(env_cfg.terminations)):
    setattr(env_cfg.terminations, _name, None)
env_cfg.terminations.total_terminates = TerminationTermCfg(func=il_time_out, time_out=True)
env_cfg.episode_length_s = 60.0
agent_cfg = load_cfg_from_registry(TASK, "rsl_rl_cfg_entry_point")
env = ParkourRslRlVecEnvWrapper(gym.make(TASK, cfg=env_cfg), clip_actions=agent_cfg.clip_actions)
uw = env.unwrapped
dev = uw.device
term = uw.action_manager.get_term("joint_pos")
duty, slop = term._duty, term._slop
assert duty is not None and slop is not None and term._hip_pin_dr is None and term._contract is None
assert slop.geometry == "hw_2026_11_24_sla08"
robot = uw.scene["robot"]
A = uw.action_manager.total_action_dim
dt, pdt = float(uw.step_dt), float(uw.physics_dt)

corner = [e // 4 if e < 16 else (e - 16) // 12 for e in range(N)]
_orig_draw = slop.draw


def draw_corners(k):
    """Every env at its corner (the reset below redraws all envs in id order; a later partial reset keeps its draw)."""
    d = _orig_draw(k)
    if k != N:
        return d
    d["kv"][:] = torch.tensor([CORNERS[c][0] for c in corner], dtype=torch.float64)[:, None]
    d["ratio"][:] = torch.tensor([CORNERS[c][1] for c in corner], dtype=torch.float64)[:, None]
    return d


slop.draw = draw_corners
obs, _ = env.get_observations()
slop.reset(term, None)                     # the corners' gains written; re-sync the rods to the live pose (no snap)
term._rod_sync_needed[:] = True
k_h = slop.k[0].clone()
A_ENVS = slice(0, 16)
for typ in ("hip", "knee"):
    for name in da.LAW_PARAMS:
        v = float(duty.priors[typ][name][0])
        duty.laws[typ].p[name][A_ENVS] = min(v, da.I_LIM_MAX_A) if name == "i_lim" else v   # the board's 9.9 A at most
duty.duty_cap[A_ENVS] = 1.0
duty.delay_s[A_ENVS] = 0.0
gen = torch.Generator().manual_seed(args.seed)
forced = torch.zeros(N, dtype=torch.bool)
forced[16:] = torch.arange(16, N) % 2 == 1
cr = 2e-5 + 3e-5 * torch.rand((N, 6), generator=gen)
duty.laws["hip"].p["creep"][forced.to(dev)] = cr[forced].to(dev, duty.laws["hip"].dtype)

trace = {"f": [], "speed": [], "current": []}
_orig_step = duty.laws["hip"].step


def traced_step(dt_, force=None, **kw):
    dx = _orig_step(dt_, force=force, **kw)
    trace["f"].append(force.detach().float().cpu().clone())
    trace["speed"].append((dx / dt_).detach().float().cpu().clone())
    trace["current"].append(duty.laws["hip"].current.detach().float().cpu().clone())
    return dx


duty.laws["hip"].step = traced_step
n_hold, n_drive = int(round(T_HOLD_S / dt)), int(round(T_DRIVE_S / dt))
z, dones = [], []
drive = torch.zeros(N, device=dev)
drive[0:16] = torch.tensor([1.0 if e % 4 < 2 else 0.4 for e in range(16)], device=dev)
for t in range(n_hold + n_drive):
    a = torch.zeros((N, A), device=dev)
    if t >= n_hold:
        for c in term._pitch_action_cols:
            a[:, c] = drive
    obs, _, d, _ = env.step(a)
    z.append(robot.data.root_pos_w[:, 2].detach().cpu().clone())
    dones.append(d.detach().cpu().clone())
F, V, I = (torch.stack(trace[k]).numpy() for k in ("f", "speed", "current"))   # (substeps, N, 6)
Z, D = torch.stack(z).numpy(), torch.stack(dones).numpy()
n_steps = n_hold + n_drive
assert len(F) % n_steps == 0, (len(F), n_steps)
S = len(F) // n_steps                       # hip law calls per env step (the term's substeps)
print(f"[LOAD LOOP] {len(F)} law calls over {n_steps} steps: {S} per step (step {dt} s, physics {pdt} s)", flush=True)
np.savez_compressed(out / "trace.npz", f=F, speed=V, current=I, z=Z)
s_drive, s_last = n_hold * S, (n_steps - int(round(1.0 / dt))) * S
p = {k: v.detach().float().cpu().numpy() for k, v in duty.laws["hip"].p.items()}
cap = duty.duty_cap[:, 0].detach().float().cpu().numpy()


def line_speed(e, j, d, f):
    """The law's steady speed at duty d against the rod load f (#45's line)."""
    q = {k: float(v[e, j]) for k, v in p.items()}
    share = min(max((abs(d) - q["dead_band"]) / max(1 - q["dead_band"], 1e-6), 0.0), 1.0)
    f_eff = min(share * q["f_stall"], q["k_f"] * (q["i_lim"] - q["i_idle"]))
    f_opp = max(0.0, math.copysign(1.0, d) * f)
    return math.copysign(1.0, d) * share * q["v_max"] * (max(0.0, 1.0 - f_opp / f_eff) if f_eff > 0 else 0.0)


def lag1(x):
    dx = np.diff(x)
    if dx.std() < 1e-9:
        return 0.0
    return float(np.corrcoef(dx[:-1], dx[1:])[0, 1])


res = {"what": "SLA08 slop PR: #45's load-loop acceptance (a), (b) at slop's stiffness corners", "imported": imported,
       "env_vars": want, "seed": args.seed, "step_dt": dt, "physics_dt": pdt, "zeta": ZETA, "dones": int(D.sum()),
       "nan": bool(not np.isfinite(F).all()), "a": [], "b": [],
       "done_envs": {int(e): int(np.argmax(D[:, e])) for e in range(N) if D[:, e].any()}}
DONE = set(res["done_envs"])


def alternating(f):
    """Share of substeps where the read load's change flips sign with both changes over 50 N (#45's D1 signature)."""
    df = np.diff(f, axis=0)
    return float(((df[1:] * df[:-1] < 0) & (np.abs(df[1:]) > 50) & (np.abs(df[:-1]) > 50)).mean())

for c, (kv, ratio) in enumerate(CORNERS):
    kh = k_h[[e for e in range(N) if corner[e] == c]].float().cpu().numpy()
    for dval in (1.0, 0.4):
        es = [e for e in range(16) if corner[e] == c and abs(float(drive[e]) - dval) < 1e-6]
        f, v, cur = F[s_drive:, es], V[s_drive:, es], I[s_drive:, es]
        flips = (np.sign(f[1:]) * np.sign(f[:-1]) < 0).mean()
        assisting = (f < -1.0).mean()                             # + = the rod pushes against an extending drive
        cur_step = (np.abs(np.diff(cur, axis=0)) > 3.0).mean()
        fl, vl = F[s_last:, es], V[s_last:, es]
        dev_line = [abs(float(vl[s, i, j]) - line_speed(e, j, dval, float(fl[s, i, j]))) / float(p["v_max"][e, j])
                    for s in range(vl.shape[0]) for i, e in enumerate(es) for j in range(6)]
        res["a"].append({"kv": kv, "ratio": ratio, "duty": dval, "envs": es,
                         "hip_k_nm_per_rad": [float(kh.min()), float(kh.max())],
                         "sign_flip_frac": float(flips), "assisting_read_frac": float(assisting),
                         "current_step_gt_3A_frac": float(cur_step),
                         "last1s_load_n_p5_p95": [float(np.percentile(fl, 5)), float(np.percentile(fl, 95))],
                         "last1s_substep_change_n_median_p99": [float(np.median(np.abs(np.diff(fl, axis=0)))),
                                                                 float(np.percentile(np.abs(np.diff(fl, axis=0)), 99))],
                         "last1s_speed_dev_from_line_frac_vmax_p90_max": [float(np.percentile(dev_line, 90)),
                                                                          float(max(dev_line))],
                         "last1s_speed_mm_s_max": float(1000 * np.abs(vl).max()),
                         "lag1_autocorr_median": float(np.median([lag1(F[s_drive:, e, j]) for e in es for j in range(6)])),
                         "body_rise_mm": [float(1000 * (Z[-1, e] - Z[n_hold - 1, e])) for e in es],
                         "alternating_gt_50N_frac": alternating(f),
                         "last1s_load_range_n_max": float((fl.max(0) - fl.min(0)).max()),
                         "last1s_body_z_range_mm": [float(1000 * (Z[-50:, e].max() - Z[-50:, e].min())) for e in es],
                         "envs_with_done": [e for e in es if e in DONE]})
    for frc in (False, True):
        es = [e for e in range(16, N) if corner[e] == c and bool(forced[e]) == frc]
        fl, vl = F[s_last:, es], V[s_last:, es]
        chat = (np.abs(vl) > 0.05).mean(axis=0) > 0.5
        sink = [float(1000 * (Z[-1, e] - Z[int(round(0.5 / dt)), e])) for e in es]
        late = [float(1000 * (Z[-1, e] - Z[int(round(2.5 / dt)), e])) for e in es]   # the springs' settle is over
        # #45's cross-check: the hips' creep the law predicts at the read load over 2.5-4.5 s (creep (|F| - hold),
        # mean over the six hips) beside the law's traced hip speed and the body's sink rate
        s_late = int(round(2.5 / dt)) * S
        creep_check = []
        for e in es:
            fe = np.abs(F[s_late:, e])                                        # (substeps, 6)
            pred = p["creep"][e] * np.clip(fe - p["f_hold"][e], 0.0, None)
            creep_check.append({"env": e, "pred_hip_creep_mm_s": float(1000 * pred.mean()),
                                "law_hip_speed_mm_s": float(1000 * np.abs(V[s_late:, e]).mean()),
                                "body_sink_mm_s": float(-1000 * (Z[-1, e] - Z[int(round(2.5 / dt)), e])
                                                        / (len(Z) * dt - 2.5 - dt))})
        res["b"].append({"kv": kv, "ratio": ratio, "creep_forced": frc, "envs": es,
                         "pegged_gt_5kN": int((np.abs(F[-1, es]) > 5000).sum()), "largest_read_n": float(np.abs(F[:, es]).max()),
                         "chattering_hips": int(chat.sum()), "hips": int(chat.size),
                         "largest_law_speed_mm_s_last1s": float(1000 * np.abs(vl).max()),
                         "largest_law_speed_mm_s": float(1000 * np.abs(V[S:, es]).max()),
                         "sank_gt_10mm": int(sum(s < -10 for s in sink)), "sink_mm_worst_median": [min(sink), float(np.median(sink))],
                         "neg_lag1_hips": int(sum(lag1(F[s_drive:, e, j]) < -0.5 for e in es for j in range(6))),
                         "sink_2p5_to_4p5s_mm_worst_median": [min(late), float(np.median(late))],
                         "sank_2p5_to_4p5s_gt_10mm": int(sum(x < -10 for x in late)),
                         "creep_check_2p5_to_4p5s": creep_check,
                         "alternating_gt_50N_frac": alternating(F[S:, es]),
                         "envs_with_done": [e for e in es if e in DONE]})
(out / "load_loop.json").write_text(json.dumps(res, indent=1))
print("LOAD LOOP", json.dumps({k: res[k] for k in ("dones", "nan")}), flush=True)
for r in res["a"]:
    print("A", r["kv"], round(r["ratio"], 3), r["duty"], "flip", round(r["sign_flip_frac"], 4), "assist",
          round(r["assisting_read_frac"], 4), "Istep", round(r["current_step_gt_3A_frac"], 4), "load",
          [round(x) for x in r["last1s_load_n_p5_p95"]], "dF", [round(x, 1) for x in r["last1s_substep_change_n_median_p99"]],
          "dev", [round(x, 3) for x in r["last1s_speed_dev_from_line_frac_vmax_p90_max"]], "rise",
          [round(x, 1) for x in r["body_rise_mm"]], "alt", round(r["alternating_gt_50N_frac"], 4), "range",
          round(r["last1s_load_range_n_max"]), "zrange", [round(x, 1) for x in r["last1s_body_z_range_mm"]], "done",
          r["envs_with_done"], flush=True)
for r in res["b"]:
    print("B", r["kv"], round(r["ratio"], 3), "forced" if r["creep_forced"] else "drawn", "pegged", r["pegged_gt_5kN"],
          "chat", f"{r['chattering_hips']}/{r['hips']}", "vmax", round(r["largest_law_speed_mm_s_last1s"], 2),
          "sank", r["sank_gt_10mm"], "sink", [round(x, 2) for x in r["sink_mm_worst_median"]], "neglag1",
          r["neg_lag1_hips"], "late", [round(x, 2) for x in r["sink_2p5_to_4p5s_mm_worst_median"]],
          r["sank_2p5_to_4p5s_gt_10mm"], "alt", round(r["alternating_gt_50N_frac"], 4), "done", r["envs_with_done"],
          flush=True)
print("DONE ENVS", res["done_envs"], flush=True)
env.close()
app.close()
