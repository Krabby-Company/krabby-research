#!/usr/bin/env python3
"""Step 3's recordings: what the stand's robot reads through a rise and a long hold, and how high it really stands.

  stand_record.py --out DIR --seed N --hold-s 120 [--robots varied|set] [--ckpt PATH]        (Isaac's python)

The teacher drives, and holds the body at the commanded height plus an error of 38 mm (one standard deviation, at most
75 mm), so that a network can't answer "no error". 80 % of its variance is a fixed offset per robot; the rest wanders
with a 10 s time constant. Each leg wanders by 4 mm more. With ``--ckpt`` the stand network drives instead, without the
added error. ``varied``: 960 robots drawn from today's ranges. ``set``: the scorer's own set, 704 near one mid-range robot.

``DIR/rec.pt``: at 10 Hz ``body`` (robots, entries, 29), the readings of the network's own memory; ``err_in``, the true
height less the commanded one; ``h``, ``h_cam`` the true height (m) now and 60 ms before; ``h_lim``; ``phase``;
``clear``, the belly is off the table. ``now`` (robots, questions, 11 x 82): this tick's and the last 10 ticks' readings
at entry ``first_q + 10 j``, without the motors' duties, which would give the driver away. ``lift``, ``top``: the entry
of the true lift-off and of the end of the rise; ``stop``: the first entry with a stop bit (-1: none).
"""
import argparse
import math
import os
import sys
from pathlib import Path

CHECK_RISE = Path(__file__).resolve().parents[2] / "2026-12-18_p6a2_servos_check/scripts/check_rise.py"
ERR_M, ERR_FIXED, ERR_TAU_S, ERR_MAX_M, LEG_M, LEG_TAU_S = 0.038, 0.8, 10.0, 0.075, 0.004, 1.0
EVERY, Q_EVERY, LATE = 5, 10, 3                       # ticks an entry, entries a question, ticks the camera is late

ap = argparse.ArgumentParser()
ap.add_argument("--out", type=Path, required=True)
ap.add_argument("--seed", type=int, required=True)
ap.add_argument("--hold-s", type=float, required=True)
ap.add_argument("--robots", choices=("varied", "set"), default="varied")
ap.add_argument("--ckpt", type=Path, default=None)
ap.add_argument("--headless", action="store_true")
args = ap.parse_args()

driver = ["--servo", "priv"] if args.ckpt is None else ["--servo", "net", "--ckpt", str(args.ckpt.resolve()), "--kp", "20",
                                                         "--unwind-s", "4", "--hip-play-before-12-28"]
rows = ["--n-random", "960", "--repeats", "0"] if args.robots == "varied" else ["--repeats", "4"]
sys.argv = [str(CHECK_RISE), "--out", str(args.out), "--headless", "--slop", "--seed", str(args.seed), "--hold-s", str(args.hold_s),
            *driver, *rows]
text, episode = CHECK_RISE.read_text(), "EPISODE_S = 120.0\n"      # the scorer's episode is too short for these holds
assert text.count(episode) == 1, "check_rise.py changed: the episode's length can't be set"
import types  # noqa: E402

CR = types.ModuleType("check_rise")
CR.__file__ = str(CHECK_RISE)
sys.modules["check_rise"] = CR
exec(compile(text.replace(episode, f"EPISODE_S = {args.hold_s + 90.0}\n"), str(CHECK_RISE), "exec"), CR.__dict__)

import torch  # noqa: E402  (after Kit)

N, dt, dev, IN = CR.N, CR.dt, CR.dev, CR.IN
gen = torch.Generator(device=dev)
gen.manual_seed(args.seed + 991)
normal = lambda *shape: torch.randn(shape, generator=gen, device=dev)
fixed, wander, leg = ERR_M * math.sqrt(ERR_FIXED) * normal(N), ERR_M * math.sqrt(1 - ERR_FIXED) * normal(N), torch.zeros(N, 6, device=dev)


def drift(x, sd, tau):
    a = math.exp(-dt / tau)
    return a * x + sd * math.sqrt(1 - a * a) * normal(*x.shape)


if args.ckpt is None:
    Teacher = CR.ds.TeacherRule
    _step, _heights = Teacher.step, Teacher.heights

    def step(self, t, load_frac, lifted, pivot_dz, h_err=None, **k):
        wander[:], leg[:] = drift(wander, ERR_M * math.sqrt(1 - ERR_FIXED), ERR_TAU_S), drift(leg, LEG_M, LEG_TAU_S)
        return _step(self, t, load_frac, lifted, pivot_dz, h_err=h_err + (fixed + wander).clamp(-ERR_MAX_M, ERR_MAX_M), **k)

    Teacher.step, Teacher.heights = step, lambda self, *a, **k: _heights(self, *a, **k) + leg

at, i = {}, 0
layout = CR.CONTRACT["layout"]
for f in layout["frame"]:
    at[f["name"]] = list(range(i, i + int(f["n"])))
    i += int(f["n"])
FRAME, limits = i, sum(int(f["n"]) for f in layout["limits"])
assert layout["command"]["stand"][0]["name"] == "cmd_h_lim" and layout["memory"]["stand"]["fields"][-1] == "cmd_h_lim", layout["memory"]
BODY = [c for name in layout["memory"]["stand"]["fields"][:-1] for c in at[name]] + [FRAME + limits]
KEEP = [c for name, cols in at.items() if "duty" not in name for c in cols]
HIST = FRAME + limits + sum(int(f["n"]) for f in layout["command"]["stand"])
NOW = torch.tensor(KEEP + [HIST + FRAME * j + c for j in range(int(CR.CONTRACT["history_ticks"])) for c in KEEP], device=dev)
first_q = torch.arange(N, device=dev) % Q_EVERY
log, st = {k: [] for k in ("body", "err_in", "h", "h_cam", "h_lim", "phase", "clear")}, {"k": 0, "late": []}
now, lift, stop = [], torch.full((N,), -1, device=dev), torch.full((N,), -1, device=dev)


def recorded(drive):
    def step(obs, s):
        gap = CR.sc.corner_gaps().mean(1)
        if st["k"] == 0:
            st["gap0"], st["h0"] = gap, s["h_lim"].float() - CR.RATE_M_S * dt      # the start height: the ramp is one tick in
        h = (st["h0"] + gap - st["gap0"]).float()
        st["late"] = (st["late"] + [h])[-LATE - 1:]
        e = st["k"] // EVERY
        lift[(lift < 0) & s["lifted"]] = e
        stop[(stop < 0) & (s["bits"] != 0) & (s["phase"] < 2)] = e
        if st["k"] % EVERY == 0 and bool((s["phase"] < 2).any()):
            for key, v in (("body", obs[:, BODY].half()), ("err_in", (h - s["h_lim"].float()) / IN), ("h", h), ("h_cam", st["late"][0]),
                           ("h_lim", s["h_lim"].float()), ("phase", s["phase"].to(torch.int8)), ("clear", CR.sc.corner_gaps().min(1).values > 0.1 * IN)):
                log[key].append(v.cpu())
            ask = (e % Q_EVERY == first_q).nonzero().squeeze(1)
            now.append((e, ask.cpu(), obs[ask][:, NOW].half().cpu()))
        st["k"] += 1
        return drive(obs, s)
    return step


drive, servo_cfg = CR.scoring_driver()
rnd = CR.rise(args.seed, recorded(drive), hold_s=args.hold_s)
rec = {k: torch.stack(v, 1) for k, v in log.items()}
T = rec["phase"].shape[1]
q = torch.zeros((N, (T + Q_EVERY - 1) // Q_EVERY, len(NOW)), dtype=torch.float16)
for e, ask, v in now:
    q[ask, e // Q_EVERY] = v
hold = rec["phase"] == 1
rec.update(now=q, first_q=first_q.cpu(), lift=lift.cpu(), stop=stop.cpu(), top=hold.int().argmax(1), length=(rec["phase"] < 2).sum(1),
           kind=[r["kind"] for r in rnd["rows"]], fell=torch.tensor([bool(r["G4_fell"]) for r in rnd["rows"]]), hz=round(1 / dt / EVERY),
           seed=args.seed, hold_s=args.hold_s, driver="net" if args.ckpt else "teacher", nan_seen=rnd["nan_seen"],
           fixed_m=fixed.cpu(), servo_cfg=servo_cfg)
torch.save(rec, args.out / "rec.pt")
err = rec["err_in"][:, T - 20]
print("RECORDED", {"robots": N, "entries": T, "nan": rnd["nan_seen"], "lifted": int((lift >= 0).sum()), "stopped": int((stop >= 0).sum()),
                   "fell": int(rec["fell"].sum()), "clear at the end": int(rec["clear"][:, T - 20].sum()), "end error sd in": round(float(err.std()), 2),
                   "within 1 in": round(float((err.abs() <= 1).float().mean()), 3), "GB": round((args.out / "rec.pt").stat().st_size / 1e9, 2),
                   "wall_s": round(rnd["wall_s"])}, flush=True)
os._exit(0)
