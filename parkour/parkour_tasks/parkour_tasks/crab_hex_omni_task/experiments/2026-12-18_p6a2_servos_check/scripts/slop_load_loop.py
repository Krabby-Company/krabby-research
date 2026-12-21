#!/usr/bin/env python3
"""SLA08 slop PR: #45's two load-loop acceptance checks, re-run on soft legs at slop's stiffness corners.

#45 (P6a2 PR B) stabilised the duty law's load loop: each rod's load is read from the joint PD's applied torque, and
the law solves its speed with the PD's damping term. Slop replaces those joint gains with soft series springs
(``SlopDR.joint_gains``: k from kv and ratio, d from zeta), so the loop changes. Same plant and mode as #45's runs
(``A15+B_hw1124_sla08``, ``KRABBY_ACTION_MODE=duty``, no pins, no contract), 16 envs per corner, every law call traced
per substep. The corners (:data:`CORNERS`, P6b PR 2's bands: kv 2.3 and 25 kN/m x knee / hip ratio 1/3 and 3, and 2.3 x
ratio 1, each x lash 0 and 7 mm on every joint; zeta 0.03; no yaw, home or toe; ``--corners`` and ``--zeta`` for others):

* (a) four envs per corner, the law at its prior centre, duty cap 1, no delay: 1.5 s at duty 0, then all six
  hips at +1 (two envs per corner) or +0.4 (two) for 3 s, knees at 0. Judged: chatter (:func:`verdict`), and no sign
  flip of the read load in the drive's last 1 s. #45 also judged the flips before that, assisting reads, current steps
  over 3 A and the speed against the law's line; those are only recorded here.
* (b) twelve per corner, the law's own draws, duty 0 throughout (4.5 s, then 10 s more: at zeta 0.03 a soft body is still
  bouncing by 25-50 mm at 4.5 s, which would read as a sink); the odd envs have every hip's
  creep forced onto 2e-5..5e-5 m/s/N (#45's D2 case). No chatter = no hip pegged above 5 kN, none whose law speed
  is over 50 mm/s on more than half the substeps of the last 1 s. The sink (P6b PR 2, in place of #45's 10 mm, a
  stiff-leg threshold):
  - it settles: the body's rate, a straight line fitted over the last 5 s, is under 1 mm/s plus the creep law's own mean
    rate over the same 5 s: both laws' rod speeds (at duty 0 they are the creep) through each joint's lever from rod to
    body height, mean over the legs. (A fit, not two points: the softest corners still bounce by up to 9 mm at 14.5 s.)
  - it stays within the static sag plus the creep law's sink (the same speeds, integrated), +20 %. Static sag: the drawn
    springs and lash at the start pose's levers, a level body, no friction at the toes. Both sinks count from the body's
    height as the legs reach the ground (the mean gap from the toes' start height to the lowest each got).
Both limits allow for the creep law's own motion, so passing means the sink is accounted for, not that the robot holds.
A robot that ever tilts past 15 degrees (G4's line) toppled. Fixed duty with nobody correcting is a harsher case than a
rise, so that is counted and reported, not failed (Nick, 12-21). Each corner's verdict (:func:`verdict`) is over the robots
that stayed up: "fail" on chatter, or on a sink that doesn't settle or passes the limit; "not judged" when no duty-0 robot
stayed up; else "pass".

``--drawn N`` puts N robots from the bands' own draws (kv, ratio, zeta and lash, leg by leg; no offsets) in (b) instead of
the corners; with ``--hip-law frozen`` it counts the ones that topple without the hips giving way.

``--hip-law`` separates a law gone unstable from a leg folding (the soft corner's trace): ``frozen`` holds the hip rods
where they are; ``steady:V`` moves the driven hips' at V mm/s whatever the load, the law's push without its load loop.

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
CORNERS = [(kv, ratio, lash) for kv, ratio in ((2300.0, 1 / 3), (2300.0, 1.0), (2300.0, 3.0), (25000.0, 1 / 3), (25000.0, 3.0))
           for lash in (0.0, 7.0)]
ZETA = 0.03
if "--corners" in sys.argv[1:]:             # KV:RATIO:LASH_MM,...
    CORNERS = [tuple(float(x) for x in c.split(":")) for c in sys.argv[sys.argv.index("--corners") + 1].split(",")]
if "--zeta" in sys.argv[1:]:
    ZETA = float(sys.argv[sys.argv.index("--zeta") + 1])
DRAWN = int(sys.argv[sys.argv.index("--drawn") + 1]) if "--drawn" in sys.argv[1:] else 0
if DRAWN:
    CORNERS = [(math.nan,) * 3]             # one group, each robot at its own draw
T_HOLD_S, T_DRIVE_S, T_SETTLE_S = 1.5, 3.0, 10.0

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
             "KRABBY_ACTION_MODE": "duty", "KRABBY_DR_SLOP_KV": "2300:25000", "KRABBY_DR_SLOP_RATIO": f"{1 / 3!r}:3",
             "KRABBY_DR_SLOP_ZETA": f"{ZETA}:{ZETA}", "KRABBY_DR_SLOP_PLAY": "0:7"})
if DRAWN:
    sys.path.insert(0, str(HERE))
    from band_table import SLOP_ENV  # noqa: E402

    want.update({k: SLOP_ENV[k] for k in want if k.startswith("KRABBY_DR_SLOP_")})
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
ap.add_argument("--corners", help="KV:RATIO:LASH_MM[,...] in place of CORNERS (read before Kit)")
ap.add_argument("--zeta", type=float, help="in place of ZETA (read before Kit)")
ap.add_argument("--drawn", type=int, default=0, help="N robots from the bands' draws in (b), no corners (read before Kit)")
ap.add_argument("--hip-law", default="law", help="law, frozen, or steady:MM_PER_S (see the docstring)")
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

NA, NB = 4, DRAWN or 12                     # envs per corner in (a) and in (b)
N_A = NA * len(CORNERS)
N = N_A + NB * len(CORNERS)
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

corner = [e // NA if e < N_A else (e - N_A) // NB for e in range(N)]
_orig_draw = slop.draw


def draw_corners(k):
    """Every env at its corner (the reset below redraws all envs in id order; a later partial reset keeps its draw)."""
    d = _orig_draw(k)
    if k != N or DRAWN:
        return d
    d["kv"][:] = torch.tensor([CORNERS[c][0] for c in corner], dtype=torch.float64)[:, None]
    d["ratio"][:] = torch.tensor([CORNERS[c][1] for c in corner], dtype=torch.float64)[:, None]
    d["play_mm"][:] = torch.tensor([CORNERS[c][2] for c in corner], dtype=torch.float64)[:, None]
    return d


slop.draw = draw_corners
obs, _ = env.get_observations()
slop.reset(term, None)                     # the corners' gains written; re-sync the rods to the live pose (no snap)
term._rod_sync_needed[:] = True
k_h = slop.k[0].clone()
A_ENVS = slice(0, N_A)
for typ in ("hip", "knee"):
    for name in da.LAW_PARAMS:
        v = float(duty.priors[typ][name][0])
        duty.laws[typ].p[name][A_ENVS] = min(v, da.I_LIM_MAX_A) if name == "i_lim" else v   # the board's 9.9 A at most
duty.duty_cap[A_ENVS] = 1.0
duty.delay_s[A_ENVS] = 0.0
gen = torch.Generator().manual_seed(args.seed)
forced = torch.zeros(N, dtype=torch.bool)
forced[N_A:] = (torch.arange(N_A, N) % 2 == 1) & (not DRAWN)
cr = 2e-5 + 3e-5 * torch.rand((N, 6), generator=gen)
duty.laws["hip"].p["creep"][forced.to(dev)] = cr[forced].to(dev, duty.laws["hip"].dtype)

trace = {"f": [], "speed": [], "current": [], "knee_f": [], "knee_speed": []}
_orig_step = {typ: duty.laws[typ].step for typ in ("hip", "knee")}
HIP_LAW, _, _v = args.hip_law.partition(":")
assert HIP_LAW in ("law", "frozen", "steady") and (HIP_LAW == "steady") == bool(_v), args.hip_law
STEADY_M_S = float(_v) / 1000.0 if _v else 0.0


def traced_step(dt_, force=None, **kw):
    dx = _orig_step["hip"](dt_, force=force, **kw)
    if HIP_LAW != "law":
        dx = torch.zeros_like(dx) + (duty.laws["hip"].applied != 0) * STEADY_M_S * dt_
    trace["f"].append(force.detach().float().cpu().clone())
    trace["speed"].append((dx / dt_).detach().float().cpu().clone())
    trace["current"].append(duty.laws["hip"].current.detach().float().cpu().clone())
    return dx


def traced_knee_step(dt_, force=None, **kw):
    dx = _orig_step["knee"](dt_, force=force, **kw)
    trace["knee_f"].append(force.detach().float().cpu().clone())
    trace["knee_speed"].append((dx / dt_).detach().float().cpu().clone())
    return dx


duty.laws["hip"].step, duty.laws["knee"].step = traced_step, traced_knee_step
MOUNT = getattr(term, "knee_mount", duty.linkage.DEFAULT_KNEE_MOUNT)
feet = [list(robot.body_names).index(f"{leg}_Footpad") for leg in slop.legs]
hip_ids, knee_ids = list(term._pitch_joint_ids), list(term._knee_joint_ids)


def pose():
    """Per env and leg, now: body height, tilt, toe height, joint angles and targets (rad), and each joint's levers: the
    toe's height per rad (``|dz/dtheta|``, PhysX's Jacobian) and the rod's arm (m)."""
    q, qt = robot.data.joint_pos, robot.data.joint_pos_target
    th, tk = q[:, hip_ids], q[:, knee_ids] * term._knee_sign
    jac = robot.root_physx_view.get_jacobians()[:, feet, 2, 6:]                     # (N, 6 toes, joints)
    legs_ = torch.arange(6, device=dev)
    up = -robot.data.projected_gravity_b[:, 2]
    return {k: v.detach().float().cpu().clone() for k, v in {
        "z": robot.data.root_pos_w[:, 2], "tilt": torch.rad2deg(torch.arccos(up.clamp(-1, 1))),
        "toe_z": robot.data.body_pos_w[:, feet, 2], "th": th, "tk": tk, "th_t": qt[:, hip_ids],
        "tk_t": qt[:, knee_ids] * term._knee_sign,
        "jz_h": jac[:, legs_, torch.tensor(hip_ids, device=dev)].abs(),
        "jz_k": jac[:, legs_, torch.tensor(knee_ids, device=dev)].abs(),
        "arm_h": duty.linkage.hip_moment_arm(th),
        "arm_k": duty.linkage.knee_moment_arm(th, tk, mount=MOUNT)}.items()}


P0, poses = pose(), []
n_hold, n_drive, n_settle = (int(round(x / dt)) for x in (T_HOLD_S, T_DRIVE_S, T_SETTLE_S))
z, dones = [], []
drive = torch.zeros(N, device=dev)
drive[A_ENVS] = torch.tensor([1.0 if e % 4 < 2 else 0.4 for e in range(N_A)], device=dev)
for t in range(n_hold + n_drive + n_settle):
    a = torch.zeros((N, A), device=dev)
    if n_hold <= t < n_hold + n_drive:
        for c in term._pitch_action_cols:
            a[:, c] = drive
    obs, _, d, _ = env.step(a)
    poses.append(pose())
    z.append(poses[-1]["z"])
    dones.append(d.detach().cpu().clone())
F, V, I, FK, VK = (torch.stack(trace[k]).numpy() for k in ("f", "speed", "current", "knee_f", "knee_speed"))  # (substeps, N, 6)
P = {k: torch.stack([q[k] for q in poses]).numpy() for k in P0}               # (steps, N[, 6])
Z, D = torch.stack(z).numpy(), torch.stack(dones).numpy()
n_a, n_steps = n_hold + n_drive, n_hold + n_drive + n_settle        # (a) is read to n_a, (b) to the end
assert len(F) % n_steps == 0, (len(F), n_steps)
S = len(F) // n_steps                       # hip law calls per env step (the term's substeps)
print(f"[LOAD LOOP] {len(F)} law calls over {n_steps} steps: {S} per step (step {dt} s, physics {pdt} s)", flush=True)
np.savez_compressed(out / "trace.npz", f=F, speed=V, current=I, knee_f=FK, knee_speed=VK,
                    **{f"start_{k}": v.numpy() for k, v in P0.items()}, corner=np.array(corner), drive=drive.cpu().numpy(), forced=forced.numpy(), S=S, dt=dt, **P)
s_drive, s_a, s_last_a, s_last = n_hold * S, n_a * S, (n_a - int(round(1.0 / dt))) * S, (n_steps - int(round(1.0 / dt))) * S
p = {k: v.detach().float().cpu().numpy() for k, v in duty.laws["hip"].p.items()}
cap = duty.duty_cap[:, 0].detach().float().cpu().numpy()


def line_speed(e, j, d, f):
    """The law's steady speed at duty d against the rod load f (#45's line)."""
    q = {k: float(v[e, j]) for k, v in p.items()}
    share = min(max((abs(d) - q["dead_band"]) / max(1 - q["dead_band"], 1e-6), 0.0), 1.0)
    f_eff = min(share * q["f_stall"], q["k_f"] * (q["i_lim"] - q["i_idle"]))
    f_opp = max(0.0, math.copysign(1.0, d) * f)
    return math.copysign(1.0, d) * share * q["v_max"] * (max(0.0, 1.0 - f_opp / f_eff) if f_eff > 0 else 0.0)


MASS = robot.root_physx_view.get_masses().sum(dim=1).cpu().numpy()
K = {j: slop.k[j].double().cpu().numpy() for j in (0, 1)}                    # joint stiffness (N, 6)
LASH = {j: 2.0 * slop.band[j].double().cpu().numpy() for j in (0, 1)}        # full lash at the joint (rad)
# the creep law's sink rate (m/s) per env step: both laws' rod speeds through rod -> joint -> toe height, mean over the legs
CREEP = np.abs(V).reshape(n_steps, S, N, 6).mean(axis=1) * P["jz_h"] / P["arm_h"].clip(1e-3) \
    + np.abs(VK).reshape(n_steps, S, N, 6).mean(axis=1) * P["jz_k"] / P["arm_k"].clip(1e-3)
CREEP = CREEP.mean(axis=2)
TOPPLED = {e for e in range(N) if (P["tilt"][:n_a if e < N_A else n_steps, e] > 15.0).any()}      # ever, in its own window


def sink_check(e):
    """The two conditions on env ``e``'s sink at duty 0 (the module docstring), in mm and mm/s."""
    jh, jk = P0["jz_h"][e].double().numpy(), P0["jz_k"][e].double().numpy()
    kv = 1.0 / (jh ** 2 / K[0][e] + jk ** 2 / K[1][e])                      # the drawn springs at the start pose (N/m)
    lash = jh * LASH[0][e] + jk * LASH[1][e]
    n5 = int(round(5.0 / dt))
    gap = P0["toe_z"][e].double().numpy() - P["toe_z"][:, e].min(axis=0)     # a toppled robot's toes come up again
    lo, hi = 0.0, 3.0
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if (kv * np.clip(mid - gap - lash, 0.0, None)).sum() < MASS[e] * 9.81 else (lo, mid)
    static = 1000 * float(hi - gap.mean())
    creep = 1000 * float(CREEP[:, e].sum() * dt)
    sink = 1000 * float(float(P0["z"][e]) - float(Z[-1, e]) - gap.mean())
    rate, creep_rate = -1000 * float(np.polyfit(np.arange(n5) * dt, Z[-n5:, e], 1)[0]), 1000 * float(CREEP[-n5:, e].mean())
    return {"env": e, "kv": float(slop.kv[e].log().mean().exp()), "ratio": float(slop.ratio[e].log().mean().exp()), "sink_mm": sink, "static_sag_mm": static, "creep_sink_mm": creep, "rate_last5s_mm_s": rate,
            "creep_rate_last5s_mm_s": creep_rate, "tilt_deg_end": float(P["tilt"][-1, e]),
            "toppled_4p5s": bool((P["tilt"][:n_a, e] > 15.0).any()), "toppled": bool(e in TOPPLED), "settles": bool(e not in TOPPLED and rate < 1.0 + creep_rate),
            "within_sag": bool(e not in TOPPLED and sink <= 1.2 * (static + creep))}


def lag1(x):
    dx = np.diff(x)
    if dx.std() < 1e-9:
        return 0.0
    return float(np.corrcoef(dx[:-1], dx[1:])[0, 1])


res = {"what": "#45's load-loop acceptance (a), (b) at slop's corners (P6b PR 2)", "imported": imported,
       "hip_law": args.hip_law, "mass_kg": float(MASS.mean()),
       "env_vars": want, "seed": args.seed, "step_dt": dt, "physics_dt": pdt, "zeta": ZETA, "dones": int(D.sum()),
       "nan": bool(not np.isfinite(F).all()), "drawn": DRAWN, "corners": [], "a": [], "b": [],
       "done_envs": {int(e): int(np.argmax(D[:, e])) for e in range(N) if D[:, e].any()}}
DONE = set(res["done_envs"])


def alternating(f):
    """Share of substeps where the read load's change flips sign with both changes over 50 N (#45's D1 signature)."""
    df = np.diff(f, axis=0)
    return float(((df[1:] * df[:-1] < 0) & (np.abs(df[1:]) > 50) & (np.abs(df[:-1]) > 50)).mean())



def verdict(c):
    """Corner ``c``'s verdict and its reasons (the module docstring). Chatter: the read load alternates (above) on over 1 %
    of the substeps its robots stood, 0.5 to 4.5 s in or until the tilt passes 15 degrees, or a duty-0 hip of a robot that stayed up
    is pegged above 5 kN or runs over 50 mm/s for more than half the last second. Also failed: a driven robot that stayed
    up whose read load still changes sign in the last second."""
    es = [e for e in range(N) if corner[e] == c]
    up, up_b = [e for e in es if e not in TOPPLED], [e for e in es if e not in TOPPLED and e >= N_A]
    df = np.diff(F[:s_a, es], axis=0)
    alt = (df[1:] * df[:-1] < 0) & (np.abs(df[1:]) > 50) & (np.abs(df[:-1]) > 50)               # (substeps - 2, robots, 6)
    stood = ~np.maximum.accumulate(P["tilt"][:n_a, es] > 15.0, axis=0).repeat(S, axis=0)[2:]
    stood[:int(round(0.5 / dt)) * S] = False
    share = float(alt[stood].mean()) if stood.any() else 0.0
    why = []
    if share > 0.01:
        why.append(f"chatter: the load alternates on {100 * share:.1f} % of the substeps stood")
    if len(up_b) and ((np.abs(F[-1, up_b]) > 5000).any() or ((np.abs(V[s_last:, up_b]) > 0.05).mean(axis=0) > 0.5).any()):
        why.append("chatter: a duty-0 hip pegged or running")
    driven = [e for e in up if e < N_A]
    if len(driven) and (np.sign(F[s_last_a + 1:s_a, driven]) * np.sign(F[s_last_a:s_a - 1, driven]) < 0).any():
        why.append("a driven robot's load still changes sign in the last second")
    sinks = [sink_check(e) for e in up_b]
    for k, what in (("settles", "still sinking"), ("within_sag", "past the sag limit")):
        n = sum(not x[k] for x in sinks)
        if n:
            why.append(f"{n} of {len(sinks)} at duty 0 {what}")
    judged = {"verdict": "fail" if why else "pass" if sinks else "not judged", "why": why} if HIP_LAW == "law" else {}
    return {**judged, "robots": len(es), "toppled": len(es) - len(up),
            "toppled_driven": sum(e < N_A for e in es if e in TOPPLED),
            "toppled_duty0_4p5s": int((P["tilt"][:n_a, [e for e in es if e >= N_A]] > 15.0).any(axis=0).sum()), "alternating_share_while_standing": share}


for c, (kv, ratio, lash_mm) in enumerate(CORNERS):
    if not DRAWN:
        res["corners"].append({"kv": kv, "ratio": ratio, "lash_mm": lash_mm, **verdict(c)})
    kh = k_h[[e for e in range(N) if corner[e] == c]].float().cpu().numpy()
    for dval in (1.0, 0.4):
        es = [e for e in range(N_A) if corner[e] == c and abs(float(drive[e]) - dval) < 1e-6]
        f, v, cur = F[s_drive:s_a, es], V[s_drive:s_a, es], I[s_drive:s_a, es]
        flips = (np.sign(f[1:]) * np.sign(f[:-1]) < 0).mean()
        assisting = (f < -1.0).mean()                             # + = the rod pushes against an extending drive
        cur_step = (np.abs(np.diff(cur, axis=0)) > 3.0).mean()
        fl, vl = F[s_last_a:s_a, es], V[s_last_a:s_a, es]
        dev_line = [abs(float(vl[s, i, j]) - line_speed(e, j, dval, float(fl[s, i, j]))) / float(p["v_max"][e, j])
                    for s in range(vl.shape[0]) for i, e in enumerate(es) for j in range(6)]
        res["a"].append({"kv": kv, "ratio": ratio, "lash_mm": lash_mm, "duty": dval, "envs": es,
                         "hip_k_nm_per_rad": [float(kh.min()), float(kh.max())],
                         "sign_flip_frac": float(flips), "assisting_read_frac": float(assisting),
                         "current_step_gt_3A_frac": float(cur_step),
                         "last1s_load_n_p5_p95": [float(np.percentile(fl, 5)), float(np.percentile(fl, 95))],
                         "last1s_substep_change_n_median_p99": [float(np.median(np.abs(np.diff(fl, axis=0)))),
                                                                 float(np.percentile(np.abs(np.diff(fl, axis=0)), 99))],
                         "last1s_speed_dev_from_line_frac_vmax_p90_max": [float(np.percentile(dev_line, 90)),
                                                                          float(max(dev_line))],
                         "last1s_speed_mm_s_max": float(1000 * np.abs(vl).max()),
                         "lag1_autocorr_median": float(np.median([lag1(F[s_drive:s_a, e, j]) for e in es for j in range(6)])),
                         "tilt_deg_end": [float(P["tilt"][n_a - 1, e]) for e in es], "toppled": sum(e in TOPPLED for e in es),
                         "last_sign_flip_s_after_drive": max((float(k) * pdt for k in np.flatnonzero(
                             (np.sign(f[1:]) * np.sign(f[:-1]) < 0).any(axis=(1, 2)))), default=None),
                         "body_rise_mm": [float(1000 * (Z[n_a - 1, e] - Z[n_hold - 1, e])) for e in es],
                         "alternating_gt_50N_frac": alternating(f),
                         "last1s_load_range_n_max": float((fl.max(0) - fl.min(0)).max()),
                         "last1s_body_z_range_mm": [float(1000 * np.ptp(Z[n_a - 50:n_a, e])) for e in es],
                         "envs_with_done": [e for e in es if e in DONE]})
    for frc in (False, True):
        es = [e for e in range(N_A, N) if corner[e] == c and bool(forced[e]) == frc]
        if not es:
            continue
        fl, vl = F[s_last:, es], V[s_last:, es]
        chat = (np.abs(vl) > 0.05).mean(axis=0) > 0.5
        sink = [float(1000 * (Z[-1, e] - Z[int(round(0.5 / dt)), e])) for e in es]
        late = [float(1000 * (Z[n_a - 1, e] - Z[int(round(2.5 / dt)), e])) for e in es]   # the springs' settle is over
        # #45's cross-check: the hips' creep the law predicts at the read load over 2.5-4.5 s (creep (|F| - hold),
        # mean over the six hips) beside the law's traced hip speed and the body's sink rate
        s_late = int(round(2.5 / dt)) * S
        creep_check = []
        for e in es:
            fe = np.abs(F[s_late:s_a, e])                                       # (substeps, 6)
            pred = p["creep"][e] * np.clip(fe - p["f_hold"][e], 0.0, None)
            creep_check.append({"env": e, "pred_hip_creep_mm_s": float(1000 * pred.mean()),
                                "law_hip_speed_mm_s": float(1000 * np.abs(V[s_late:s_a, e]).mean()),
                                "body_sink_mm_s": float(-1000 * (Z[n_a - 1, e] - Z[int(round(2.5 / dt)), e])
                                                        / (n_a * dt - 2.5 - dt))})
        sinks = [sink_check(e) for e in es]
        res["b"].append({"kv": kv, "ratio": ratio, "lash_mm": lash_mm, "creep_forced": frc, "envs": es,
                         "toppled": sum(x["toppled"] for x in sinks), "settles": sum(x["settles"] for x in sinks), "within_sag": sum(x["within_sag"] for x in sinks),
                         "sinks": sinks,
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
for r in res["corners"]:
    print("CORNER", r["kv"], round(r["ratio"], 3), r["lash_mm"], r.get("verdict", "-").upper(), r.get("why", ""), "toppled driven",
          r["toppled_driven"], "duty 0 at 4.5 s", r["toppled_duty0_4p5s"], "all", r["toppled"], "of", r["robots"], flush=True)
for r in res["a"]:
    print("A", r["kv"], round(r["ratio"], 3), r["lash_mm"], r["duty"], "flip", round(r["sign_flip_frac"], 4), "assist",
          round(r["assisting_read_frac"], 4), "Istep", round(r["current_step_gt_3A_frac"], 4), "load",
          [round(x) for x in r["last1s_load_n_p5_p95"]], "TOPPLED", r["toppled"], "last flip", r["last_sign_flip_s_after_drive"], "dF", [round(x, 1) for x in r["last1s_substep_change_n_median_p99"]],
          "dev", [round(x, 3) for x in r["last1s_speed_dev_from_line_frac_vmax_p90_max"]], "rise",
          [round(x, 1) for x in r["body_rise_mm"]], "alt", round(r["alternating_gt_50N_frac"], 4), "range",
          round(r["last1s_load_range_n_max"]), "zrange", [round(x, 1) for x in r["last1s_body_z_range_mm"]], "done",
          r["envs_with_done"], flush=True)
for r in res["b"]:
    print("B", r["kv"], round(r["ratio"], 3), r["lash_mm"], "forced" if r["creep_forced"] else "drawn", "pegged", r["pegged_gt_5kN"],
          "chat", f"{r['chattering_hips']}/{r['hips']}", "vmax", round(r["largest_law_speed_mm_s_last1s"], 2),
          "TOPPLED", r["toppled"], "SETTLES", r["settles"], "WITHIN", r["within_sag"], "of", len(r["envs"]), "sank", r["sank_gt_10mm"], "sink", [round(x, 2) for x in r["sink_mm_worst_median"]], "neglag1",
          r["neg_lag1_hips"], "late", [round(x, 2) for x in r["sink_2p5_to_4p5s_mm_worst_median"]],
          r["sank_2p5_to_4p5s_gt_10mm"], "alt", round(r["alternating_gt_50N_frac"], 4), "done", r["envs_with_done"],
          flush=True)
print("DONE ENVS", res["done_envs"], flush=True)
env.close()
app.close()
