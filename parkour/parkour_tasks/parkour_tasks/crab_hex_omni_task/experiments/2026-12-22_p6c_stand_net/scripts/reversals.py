#!/usr/bin/env python3
"""P6c PR 3: how much of the motors' reversing over the powered hold is real rod movement. One ``check_rise.py`` round.

  reversals.py --out DIR --seed N [--ckpt PATH] [--still-memory] [--reverse-from D]      (under Isaac's python)

Without ``--ckpt`` the teacher drives at the label's settings (20/s, 4 s unwinding) from the contract's delayed rods.
Counted per robot over the powered hold, the six hips and the six knees apart; ``DIR/reversals.json`` has a second's worth:

- **command**: sign changes of the commanded duty at 50 Hz, zeros skipped: ``check_rise.py``'s ``hold_reversals_per_s``
  (``largest_difference_from_check_rise`` is the check of that).
- **past_dead_band**: the same, with a duty inside that motor's own dead band counted as no drive.
- **rod_0.1mm**, **rod_0.25mm**, **rod_0.5mm**: turning points of the true rod length, read every physics step: the rod
  comes back by at least that much from its furthest point, after having moved at least that much towards it.
- **label_command**, **label_past_dead_band**: the first two for the teacher's label on the same ticks (it isn't driving).

Two quick tests of a calmer network, no training (Nick 12-24), counted on what is sent to the motors:

- ``--still-memory``: the 40 s memory the network reads is refreshed only every ``every_ticks`` (0.8 s), and on each tick
  after a stop bit, when the builder starts it afresh. The contract's own slides every tick.
- ``--reverse-from D``: a duty against the motor's last direction is sent as 0 unless it is at least ``D``.
"""
import argparse
import importlib.util
import json
import os
import statistics
import sys
from pathlib import Path

EXP = Path(__file__).resolve().parents[1]
CHECK_RISE = EXP.parent / "2026-12-18_p6a2_servos_check/scripts/check_rise.py"
LABEL = ("--kp", "20", "--unwind-s", "4")          # train.py's: scoring refuses a network trained on another label
SWINGS_MM = (0.1, 0.25, 0.5)

ap = argparse.ArgumentParser()
ap.add_argument("--out", type=Path, required=True)
ap.add_argument("--seed", type=int, required=True)
ap.add_argument("--ckpt", type=Path, default=None)
ap.add_argument("--still-memory", action="store_true")
ap.add_argument("--reverse-from", type=float, default=0.0)
ap.add_argument("--headless", action="store_true")
args = ap.parse_args()

driver_args = ["--servo", "priv", "--rods", "contract"] if args.ckpt is None else ["--servo", "net", "--ckpt", str(args.ckpt.resolve())]
sys.argv = [str(CHECK_RISE), "--out", str(args.out), "--headless", "--slop", "--repeats", "4", "--seed", str(args.seed),
            *LABEL, *driver_args]
_spec = importlib.util.spec_from_file_location("check_rise", CHECK_RISE)
CR = importlib.util.module_from_spec(_spec)
sys.modules["check_rise"] = CR
_spec.loader.exec_module(CR)

import torch  # noqa: E402  (after Kit)

N, dev, HOLD_S = CR.N, CR.dev, CR.T_END_S


class Flips:
    """Sign changes of ``(N, 12)`` values where ``on`` ``(N,)``, zeros skipped."""

    def __init__(self):
        self.last, self.n = torch.zeros((N, 12), device=dev), torch.zeros((N, 12), device=dev)

    def add(self, val, on):
        sign = torch.where(on[:, None], torch.sign(val.float()), torch.zeros_like(self.last))
        self.n += sign * self.last < 0
        self.last = torch.where(sign != 0, sign, self.last)


class Turns:
    """Turning points of ``(N, 12)`` positions whose swing reaches ``h`` on both sides, where ``on`` ``(N,)``."""

    def __init__(self, h):
        self.h, self.n = h, torch.zeros((N, 12), device=dev)
        self.hi, self.lo = torch.full((N, 12), -torch.inf, device=dev), torch.full((N, 12), torch.inf, device=dev)
        self.way = torch.zeros((N, 12), device=dev)                # +1 rising, -1 falling, 0 not yet moved by h

    def add(self, x, on):
        on = on[:, None]
        self.hi, self.lo = torch.where(on, torch.maximum(self.hi, x), self.hi), torch.where(on, torch.minimum(self.lo, x), self.lo)
        down, up = on & (self.way >= 0) & (x <= self.hi - self.h), on & (self.way <= 0) & (x >= self.lo + self.h)
        self.n += (down & (self.way > 0)) | (up & (self.way < 0))
        self.lo, self.hi = torch.where(down, x, self.lo), torch.where(up, x, self.hi)
        self.way = torch.where(down, -1.0, torch.where(up, 1.0, self.way))


flips = {k: Flips() for k in ("command", "past_dead_band", "label_command", "label_past_dead_band")}
turns = {f"rod_{h:g}mm": Turns(h) for h in SWINGS_MM}
hold, hold_ticks, samples = torch.zeros(N, dtype=torch.bool, device=dev), torch.zeros(N, device=dev), torch.zeros(N, device=dev)


def counted(drive):
    def step(obs, s):
        dh, dk = drive(obs, s)
        hold[:] = s["phase"] == 1
        hold_ticks.add_(hold.float())
        dead = torch.cat([CR.duty.laws[t].p["dead_band"] for t in ("hip", "knee")], dim=1)
        for name, duties in (("", (dh, dk)), ("label_", s["label"])):
            val = torch.cat(duties, dim=1)
            flips[name + "command"].add(val, hold)
            flips[name + "past_dead_band"].add(torch.where(val.abs() > dead, val, torch.zeros_like(val)), hold)
        return dh, dk
    return step


def still_memory(drive):
    mem, entry = CR.CONTRACT["layout"]["memory"]["stand"], {}
    for f in CR.CONTRACT["layout"]["frame"] + CR.CONTRACT["layout"]["command"]["stand"]:
        entry[f["name"]] = int(f["n"])
    size, st = int(mem["snapshots"]) * sum(entry[n] for n in mem["fields"]), {"k": 0}

    def step(obs, s):
        new = obs[:, -size:]                                     # the memory is the observation's last part
        if st["k"] % int(mem["every_ticks"]) == 0:
            st["held"] = new.clone()
        else:
            st["held"] = torch.where(st["stopped"][:, None], new, st["held"])
        st["k"], st["stopped"] = st["k"] + 1, s["bits"] != 0
        return drive(torch.cat([obs[:, :-size], st["held"]], dim=1), s)
    return step


def reverse_from(drive, least):
    way = torch.zeros((N, 12), device=dev)                       # each motor's last direction sent

    def step(obs, s):
        val = torch.cat(drive(obs, s), dim=1)
        val = torch.where((val * way < 0) & (val.abs() < least), torch.zeros_like(val), val)
        way[:] = torch.where(val != 0, torch.sign(val).float(), way)
        return val[:, :6], val[:, 6:]
    return step


_begin_substep = CR.duty.begin_substep


def begin_substep(term):                                          # the rods as the last physics step left them
    if bool(hold.any()):
        rods = torch.cat([term._hip_rod_len, term._knee_rod_len], dim=1).double() * 1000.0
        samples.add_(hold.float())
        for t in turns.values():
            t.add(rods, hold)
    return _begin_substep(term)


CR.duty.begin_substep = begin_substep
drive, servo_cfg = CR.scoring_driver()
if args.still_memory:
    drive = still_memory(drive)
if args.reverse_from:
    drive = reverse_from(drive, args.reverse_from)
rnd = CR.rise(args.seed, counted(drive))

rows = rnd["rows"]
rate = {k: torch.stack([c.n[:, :6].sum(dim=1), c.n[:, 6:].sum(dim=1)], dim=1) / HOLD_S for k, c in {**flips, **turns}.items()}
off = max(abs(float(rate["command"][i].sum()) - r["hold_reversals_per_s"]) for i, r in enumerate(rows))


def summary(kind):
    sel = [i for i, r in enumerate(rows) if r["kind"] == kind and r["lift_off_s"] is not None]
    out = {"lifted_robots": len(sel), "rise_err_in_median": statistics.median(rows[i]["rise_err_in"] for i in sel) if sel else None}
    for k, v in rate.items() if sel else ():
        v = v[sel]
        out[k] = {"all": float(v.sum(dim=1).mean()), "hips": float(v[:, 0].mean()), "knees": float(v[:, 1].mean()),
                  "median_robot": float(v.sum(dim=1).median())}
    return out


res = {"driver": "teacher" if args.ckpt is None else "net", "servo_cfg": servo_cfg, "seed": args.seed, "still_memory": args.still_memory,
       "reverse_from": args.reverse_from, "nan_seen": rnd["nan_seen"],
       "per_second_of_powered_hold": {k: summary(k) for k in ("random", "corner")},
       "largest_difference_from_check_rise": off, "rod_samples_per_tick": float((samples / hold_ticks).mean()),
       "bar": CR.GATES.bar({args.seed: rows}),
       "robots": [{"env": i, "kind": r["kind"], "band": r["band"], "end": r["end"], "lift_off_s": r["lift_off_s"],
                   "rise_err_in": r["rise_err_in"], "worst_abs_roll_pitch_deg": r["worst_abs_roll_pitch_deg"], "fell": r["G4_fell"],
                   **{k: [round(float(x), 3) for x in v[i]] for k, v in rate.items()}} for i, r in enumerate(rows)]}
(args.out / "reversals.json").write_text(json.dumps(res) + "\n")
print("REVERSALS", json.dumps({k: v for k, v in res.items() if k != "robots"}, indent=1), flush=True)
os._exit(0)
