# SPDX-License-Identifier: BSD-3-Clause
"""The two servos of P6a2 PR D (2026-12-18): what turns a posture target into duty on the duty robot in sim.

Plan section 4 (``plans/orin-stand-net/P6-duty-retrain/P6a2-PLAN.md``):

* **The privileged servo** (:class:`PrivilegedServo`, P6c's DAgger executor). It reads the TRUE rod lengths (the action
  term's rod state, no delay), the episode's true motor parameters (``DutyActuator.laws[...].p``) and the true hip pins
  (``hip_pin_dr``), turns its posture targets into rod lengths through the true linkage, and inverts the motor law
  (:func:`duty_for_speed`) for the duty that moves each rod at the speed it wants: the target's own rate plus a
  proportional pull on the rod error, with no force feed-forward by default (:data:`PRIV_FORCE_FF`). Its targets come from the teacher rule (:class:`TeacherRule`): q(h_lim) plus
  each leg's floor offset (from the start by default since Nick's 12-19 decision; sn3 ramped it in over 1 s after the
  leg's touchdown) plus a tilt loop on the tilt-induced hip-pivot heights once the belly is off the table: sn3's
  integral (gain 0.05 per 0.109 s goal tick, sn3's own rule 0.3) and, since P6b PR 2's rock trace (Nick 12-21), a
  proportional term (0.5, at every step; none in sn3's rule), each clamped +-40 mm; and, with ``from_start``, a height
  loop on the true body height (the SLA08 slop PR, 2026-12-20).
* **The posture-only servo** (:class:`PostureServo`, G3's control and decision 5's 20 Hz test). Its targets are
  q(h_lim) alone (sn3 res0's rule); it reads rod lengths from the contract's delayed 20 Hz board frames and sets duty
  from the rod-length error with a dead band, at the 50 Hz tick.

The motor law (``duty_actuator.DutyLaw``) above its dead band ``d0``: ``share = (|d| - d0) / (1 - d0)``; the rod moves at
``v = sign(d) share v_max (1 - F_opp / (share F_stall))`` = ``sign(d) v_max (share - F_opp / F_stall)`` while ``F_opp``
(the opposing part of the rod's load) stays under both ``share F_stall`` and the current limit's ``k_f (I_lim -
I_idle)``. So the duty for a speed ``v`` at a load ``F`` is ``share = |v| / v_max + F_opp / F_stall``: exact on the
line, short of the breakaway, the ramp and the command delay, which the proportional term absorbs.

Pure: torch / math / json / pathlib only (runs on CPU without Isaac).
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import torch

#: sn3's teacher (``sn3_train.py``: ``--cl-max 0.04``, the 0.109 s T line, the 1 s touchdown ramp, a leg
#: "loaded" at 0.15 of its share; ``sn3_wrapper.LOAD_FRAC_LOADED``), and "lifted" = every belly corner 0.1 in clear.
#: ``cl_gain`` 0.05 and ``cl_kp`` 0.5 (P6b PR 2, Nick 12-21 "Apply the fix"; sn3 had 0.3 and no proportional term).
#: The tilt integral adds 90 deg of lag, and on soft legs the body has little pitch stiffness about its toes, so above a
#: gain that falls with the legs' stiffness the integral pushes a 2-4 s fore-and-aft rock up instead of damping it.
#: At 0.3 per 0.109 s tick 79 of 506 lifted slop robots missed G3 (``slop_trace_report.md``); at 0.1 the softest still
#: rocked (3 of 748 lifted robots never settled in a 15 s hold; on 4242/32 holding the tilt integral stopped the rock at
#: all 16 hold times and holding the height integral never did). Halved, with ``P_cl = clamp(-cl_kp e, +-cl_max_m)`` per
#: leg under the integral's conditions (:meth:`TeacherRule.step`), no robot swung over 5 deg on three seeds and the
#: softest settled up to gain 0.08 (1.6x margin) (``experiments/2026-12-20_p6b_bands/rock_trace_report.md``).
TEACHER = {"cl_gain": 0.05, "cl_kp": 0.5, "cl_max_m": 0.04, "goal_dt_s": 0.109, "td_ramp_s": 1.0,
           "load_frac_loaded": 0.15, "lift_gap_m": 0.1 * 0.0254,
           # the from_start teacher's height loop (SLA08 slop PR, Nick 12-20 "Fix it here"): an integral on the true
           # body height's shortfall, 0.5 /s (a 2 s time constant against the duty law's 35 /s), clamped at 0.15 m (the
           # whole robot's sag at the softest band end, kv 2500 N/m, is 0.10 m), running only while the legs carry
           # at least half the robot's weight (or the belly is off the table): no windup while the belly carries most of it.
           # Until the belly first leaves the table it adds at most 0.05 m (the extra round, 2026-12-20: running the
           # tilt integral before lift-off instead raised the falls from 14 to 50 of 968; uncapped, robots whose belly
           # stayed down wound up to 0.15 m and tipped over)
           "h_ki_per_s": 0.5, "h_max_m": 0.15, "h_load_share": 0.5, "h_max_pre_lift_m": 0.05,
           # P6c's labels (Nick 12-23): the time (s) over which both sums, height and tilt, give back what the rods
           # aren't doing (None: never). While a network drives, the rods don't follow the targets and the sums wind up:
           # in the first pilot's holds the height sum asked for six times the height the body was off.
           "unwind_s": None}
#: How the teacher brings in a leg's floor offset (``TeacherRule(rule=...)``). ``from_start`` (the default, Nick
#: 12-19): the whole offset from t = 0. ``sn3``: ramped in over ``td_ramp_s`` from the leg's touchdown, sn3's own rule,
#: kept so the record's earlier runs reproduce; a leg whose floor sits below where q(h_lim) puts its toe gets no offset
#: until it touches, and on these rigid legs it may never touch (PR #52's review: MR in 113 of 256 draws). A contact
#: search (an untouched leg extending until it touches) was tried and rejected (experiments/2026-12-18_p6a2_servos_check).
TEACHER_RULES = ("from_start", "sn3")
TEACHER_RULE_DEFAULT = "from_start"
#: sn3's own tilt gain (``sn3_train.py --cl-gain 0.3``), kept for ``rule="sn3"`` (with no proportional term) so its
#: earlier runs reproduce.
SN3_CL_GAIN = 0.3
#: The privileged servo's proportional gain on the rod error (1/s). With no force feed-forward the rod error itself
#: asks for the load's share of the duty, so the gain sets the lag under load: on the pilot's table rise (PR D phase 1,
#: round 2; RECORD.md) 5/s ended the rise 2-4 in short, 15/s about 1 in, 25/s 0.6 in (1.0 in with the knees at VREF
#: 1000 mV), 35/s 0.5 in (0.8 in); 50/s 0.4 in but left legs unloaded 0.6-0.7 s at lift-off with a 3000 N hip.
#: 35/s is the lowest tested gain that kept every case that can rise inside sn3's +-1 in (0.7 per 50 Hz tick).
PRIV_KP_PER_S = 35.0
#: The privileged servo's force feed-forward: ``"none"`` (the default since PR D phase 1's second round) asks only for
#: the speed (the target's rate plus kp x the rod error); ``"measured"`` adds the rod force it reads. With six feet on
#: the ground the legs form a closed chain, and the force it reads is partly the motors' own push, so "measured" drove
#: hips and knees against each other to their limits (the first pilot: duty saturated on 99 % of ticks, RECORD.md).
PRIV_FORCE_FF = "none"
PRIV_FORCE_FF_MODES = ("none", "measured")
#: The posture-only servo: duty per metre of rod error and its dead band (m). Chosen by P6a2 PR D's sweep at the centre
#: draw on sn3's floors (gains 50, 100, 200, 400, 800 /m x bands 0.5, 1, 2, 3 mm; tables 22.5 and 24 in x rises 2 and
#: 4 in; the contract's pot model at its centre: 5 mm of play, so the hip rod reads about 7 mm short going up): no
#: setting passed all four. 200 /m with a 3 mm band (the sweep's widest) passed three, with every rise within 1 in;
#: the fourth (24-in table, 4-in rise) tilted 5.1 deg and unloaded a leg 1.9 s. 50 /m stopped 1.2-1.8 in short; 400 /m
#: and up unloaded legs at the 24-in table (experiments/2026-12-18_p6a2_servos_check).
POSTURE_GAIN_PER_M = 200.0
POSTURE_DEAD_BAND_M = 0.003


# ------------------------------------------------------------------------------------------------ the posture map
class QMap:
    """q(h): the posture map's hip and knee angles (rad, the knee in the left convention) at root height h (m), linear
    between the table's rows and clamped to its feasible ends."""

    def __init__(self, h_m, hip_rad, knee_left_rad, device="cpu"):
        self.h = torch.as_tensor(h_m, dtype=torch.float64, device=device)
        self.hip = torch.as_tensor(hip_rad, dtype=torch.float64, device=device)
        self.knee = torch.as_tensor(knee_left_rad, dtype=torch.float64, device=device)
        if self.h.ndim != 1 or self.h.numel() < 2 or not bool((self.h[1:] > self.h[:-1]).all()):
            raise ValueError("QMap: h must rise strictly")

    @classmethod
    def from_json(cls, path, device="cpu"):
        """The feasible rows of a posture-map table (PR A's ``q_sla08_nominal.json``: ``rows[i]`` with ``h_m``,
        ``feasible``, ``hip_rad``, ``knee_left_rad``)."""
        rows = [r for r in json.loads(Path(path).read_text())["rows"] if r.get("feasible")]
        if len(rows) < 2:
            raise ValueError(f"{path}: fewer than two feasible rows")
        return cls([r["h_m"] for r in rows], [r["hip_rad"] for r in rows], [r["knee_left_rad"] for r in rows], device)

    @property
    def h_range(self) -> tuple[float, float]:
        return float(self.h[0]), float(self.h[-1])

    def __call__(self, h: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
        x = h.to(torch.float64).clamp(float(self.h[0]), float(self.h[-1]))
        i = (torch.searchsorted(self.h, x.reshape(-1), right=True) - 1).clamp(0, self.h.numel() - 2).reshape(x.shape)
        w = (x - self.h[i]) / (self.h[i + 1] - self.h[i])
        hip = self.hip[i] + w * (self.hip[i + 1] - self.hip[i])
        knee = self.knee[i] + w * (self.knee[i + 1] - self.knee[i])
        return hip.to(h.dtype), knee.to(h.dtype)


def target_rods(linkage, qmap: QMap, h_leg: torch.Tensor, hip_pins=None, mount=None):
    """``(N, 6)`` hip and knee rod lengths (m) that put each leg at q(``h_leg``) through ``linkage``: the hip through
    ``hip_pins`` (a ``crab_hex_linkage.HipPins``, the true robot; None = the nominal pins), the knee on ``mount``."""
    th, tk = qmap(h_leg)
    rod_h = linkage.hip_actuator_length(th) if hip_pins is None else linkage.hip_actuator_length(th, pins=hip_pins)
    mount = linkage.DEFAULT_KNEE_MOUNT if mount is None else mount
    rod_k = linkage.knee_actuator_length(th, tk, mount=mount)
    return rod_h, rod_k


def rods_short_m(linkage, qmap: QMap, h_leg: torch.Tensor, rod_h, rod_k, hip_pins=None, mount=None,
                 dh: float = 0.005) -> torch.Tensor:
    """``(N, 6)`` the posture height (m) by which each leg's rods are short of its target ``h_leg``: the least-squares fit
    over its two rods, on the map's slope about ``h_leg``."""
    lo, hi = qmap.h_range
    mid = h_leg.clamp(lo + dh, hi - dh)
    below, above = (target_rods(linkage, qmap, mid + s * dh, hip_pins, mount) for s in (-1.0, 1.0))
    err = [t - rod for t, rod in zip(target_rods(linkage, qmap, h_leg, hip_pins, mount), (rod_h, rod_k))]
    slope = [(b - a) / (2.0 * dh) for a, b in zip(below, above)]
    return (slope[0] * err[0] + slope[1] * err[1]) / (slope[0] ** 2 + slope[1] ** 2)


def tilt_part(x: torch.Tensor, xy: torch.Tensor) -> torch.Tensor:
    """The part of ``x`` ``(N, 6)`` that a tilt of the body makes: its best plane over the legs' ``xy`` ``(N, 6, 2)``, the
    mean left out."""
    q, _ = torch.linalg.qr(xy - xy.mean(dim=1, keepdim=True))
    return (q @ (q.transpose(1, 2) @ x[:, :, None].to(q.dtype)))[:, :, 0].to(x.dtype)


# ------------------------------------------------------------------------------------------------ the law, inverted
def duty_for_speed(p: dict, v_des: torch.Tensor, force: torch.Tensor, duty_cap) -> dict:
    """The duty that moves a rod at ``v_des`` (m/s, + = extend) against its load ``force`` (N, + = the rod pushes), on
    the motor law with parameters ``p`` (``DutyLaw.p``: ``v_max``, ``dead_band``, ``f_stall``, ``k_f``, ``i_lim``,
    ``i_idle``), clamped to ``duty_cap`` (broadcastable). Returns ``{"duty", "share", "saturated" (the cap cut it),
    "current_limited" (the opposing load is at or past the current limit's force: no duty moves it)}``."""
    sgn = torch.sign(v_des)
    f_opp = (sgn * force).clamp_min(0.0)
    share = v_des.abs() / p["v_max"].clamp_min(1e-9) + f_opp / p["f_stall"].clamp_min(1e-9)
    d0 = p["dead_band"]
    mag = torch.where(sgn != 0, d0 + share * (1.0 - d0), torch.zeros_like(share))
    cap = torch.as_tensor(duty_cap, dtype=mag.dtype, device=mag.device)
    f_lim = p["k_f"] * (p["i_lim"] - p["i_idle"])
    return {"duty": sgn * torch.minimum(mag, cap), "share": share, "saturated": mag > cap,
            "current_limited": (sgn != 0) & (f_opp >= f_lim)}


# ------------------------------------------------------------------------------------------------ sn3's teacher
class TeacherRule:
    """sn3's privileged teacher on the duty robot: per leg, ``h_leg = h_lim + w f_leg + I_cl + I_h``. ``f_leg`` (m) is
    the leg's floor offset from the robot's mean floor (+ = its floor lower, the leg reaches further); ``w`` is 1 from
    the start (``rule="from_start"``, the default) or, with ``rule="sn3"``, ramps 0 -> 1 over :data:`TEACHER`
    ``td_ramp_s`` from the leg's touchdown (its load at or above ``load_frac_loaded`` of its share);
    ``I_cl`` integrates the tilt-induced height of each hip pivot (mean removed) at every goal tick once the belly is off
    the table and the leg has touched down: ``I_cl <- clamp(I_cl - cl_gain e, +-cl_max)``; under the same conditions,
    at every :meth:`step` (not only at a goal tick), ``P_cl = clamp(-cl_kp e, +-cl_max)``, else 0 (P6b PR 2's rock
    trace; ``cl_kp`` 0 with ``rule="sn3"``). ``h_leg`` adds ``P_cl`` to the sum above.

    The ``from_start`` rule also (SLA08 slop PR, 2026-12-20; ``sn3`` stays sn3's): takes each leg's floor offset net
    of its hidden toe drop (:meth:`reset`'s ``toe_drop_m``: the floors sit under the dropped toes, so the raw offset
    counts the drop twice), and closes a loop on the true body height (``I_h``, one per robot, :meth:`step`'s
    ``h_err``), which makes up the legs' sag under load at any stiffness without reading it. Before the belly first
    leaves the table it may only add ``h_max_pre_lift_m``: enough, with the ramp's own 2-4 in, to lift the softest
    robot, and too little to drive a robot whose belly stays down over onto its side.

    With ``unwind_s`` ``T`` (P6c's labels), each goal tick both sums also give back ``goal_dt_s / T`` of the gap between
    the targets and the rods (:meth:`step`'s ``short_m``): ``I_h`` its mean, ``I_cl`` its tilt. Rods that follow the
    targets leave the sums as they are. Rods that don't, because a network drives, hold ``I_h`` where the targets ask
    for ``h_ki_per_s x T`` times the height the body is off. A leg's own share of the gap stays: the label still sends a
    hanging leg to its floor."""

    def __init__(self, num_envs: int, device, n_legs: int = 6, rule: str = TEACHER_RULE_DEFAULT, **overrides):
        if rule not in TEACHER_RULES:
            raise ValueError(f"TeacherRule: rule {rule!r} is not one of {TEACHER_RULES}")
        self.rule = rule
        self.cfg = {**TEACHER, **({"cl_gain": SN3_CL_GAIN, "cl_kp": 0.0} if rule == "sn3" else {}), **overrides}
        shape = (int(num_envs), int(n_legs))
        self.f_leg = torch.zeros(shape, device=device)
        self.t_td = torch.full(shape, math.inf, device=device)
        self.i_cl = torch.zeros(shape, device=device)
        self.p_cl = torch.zeros(shape, device=device)
        self.i_h = torch.zeros(int(num_envs), device=device)
        self.lifted_once = torch.zeros(int(num_envs), dtype=torch.bool, device=device)
        self.next_goal = torch.zeros(int(num_envs), device=device)

    def reset(self, env_ids, f_leg: torch.Tensor, t0: float = 0.0, toe_drop_m: torch.Tensor | None = None) -> None:
        """Start ``env_ids`` with floor offsets ``f_leg`` ``(k, 6)`` (m, from the floors as placed; since P6b PR 1 the
        rise check passes the terrain under each toe's start xy relative to the six's mean). ``toe_drop_m``
        ``(k, 6)`` (m; leg slop's hidden toe drop, privileged; None = none): with ``from_start`` the offsets are taken
        net of it, ``f_leg - (drop - mean drop)``, the floors seen from where the rods put each toe."""
        f = f_leg.to(self.f_leg.dtype)
        if toe_drop_m is not None and self.rule == "from_start":
            d = toe_drop_m.to(f.dtype)
            f = f - (d - d.mean(dim=1, keepdim=True))
        self.f_leg[env_ids] = f
        self.t_td[env_ids] = math.inf
        self.i_cl[env_ids] = 0.0
        self.p_cl[env_ids] = 0.0
        self.i_h[env_ids] = 0.0
        self.lifted_once[env_ids] = False
        self.next_goal[env_ids] = float(t0)

    def step(self, t: float, load_frac: torch.Tensor, lifted: torch.Tensor, pivot_dz: torch.Tensor,
             h_err: torch.Tensor | None = None, short_m: torch.Tensor | None = None,
             pivot_xy: torch.Tensor | None = None) -> None:
        """Advance to time ``t`` (s): touchdowns from ``load_frac`` ``(N, 6)``; the proportional term on
        ``pivot_dz`` ``(N, 6)`` (each hip pivot's tilt-induced height, m) where ``lifted`` ``(N,)``, and at a goal tick
        the integral on it. ``h_err`` ``(N,)``
        (m; None = no height loop): ``h_lim`` less the true body height, as G2 measures the rise (``h_start`` plus the
        belly corners' mean gap gain); with ``from_start`` it is integrated at the goal ticks where the belly is off the
        table or the legs carry ``h_load_share`` of the weight, ``I_h <- clamp(I_h + h_ki dt e, -h_max, h_max)``, its
        top held at ``h_max_pre_lift`` until the belly has first left the table. ``short_m`` ``(N, 6)`` and ``pivot_xy``
        ``(N, 6, 2)`` (needed with ``unwind_s``): :func:`rods_short_m` at the current heights, and where the hip pivots
        sit on the body."""
        c = self.cfg
        give, short_h, short_cl = 0.0, 0.0, 0.0
        if c["unwind_s"] is not None:
            give = c["goal_dt_s"] / c["unwind_s"]
            short_h, short_cl = short_m.mean(dim=1).to(self.i_h.dtype), tilt_part(short_m, pivot_xy).to(self.i_cl.dtype)
        new_td = (load_frac >= c["load_frac_loaded"]) & torch.isinf(self.t_td)
        self.t_td = torch.where(new_td, torch.full_like(self.t_td, float(t)), self.t_td)
        self.lifted_once = self.lifted_once | lifted.to(self.lifted_once.device)
        e = pivot_dz - pivot_dz.mean(dim=1, keepdim=True)
        on = lifted[:, None] & torch.isfinite(self.t_td)
        self.p_cl = torch.where(on, (-c["cl_kp"] * e).clamp(-c["cl_max_m"], c["cl_max_m"]), torch.zeros_like(e))
        tick = float(t) + 1e-9 >= self.next_goal
        if bool(tick.any()):
            upd = tick[:, None] & on
            self.i_cl = torch.where(upd, (self.i_cl - c["cl_gain"] * e - give * short_cl).clamp(-c["cl_max_m"],
                                                                                              c["cl_max_m"]), self.i_cl)
            if h_err is not None and self.rule == "from_start":
                carrying = load_frac.sum(dim=1) >= c["h_load_share"] * load_frac.shape[1]
                run = tick & (lifted | carrying)
                hi = torch.where(self.lifted_once, torch.full_like(self.i_h, c["h_max_m"]),
                                 torch.full_like(self.i_h, c["h_max_pre_lift_m"]))
                step_h = c["h_ki_per_s"] * c["goal_dt_s"] * h_err.to(self.i_h.dtype) - give * short_h
                self.i_h = torch.where(run, torch.minimum((self.i_h + step_h).clamp_min(-c["h_max_m"]), hi), self.i_h)
            self.next_goal = torch.where(tick, self.next_goal + c["goal_dt_s"], self.next_goal)

    def weight(self, t: float) -> torch.Tensor:
        """The floor offsets' weight ``(N, 6)``: 1 from the start, or sn3's ramp from each leg's touchdown."""
        if self.rule == "from_start":
            return torch.ones_like(self.t_td)
        return torch.nan_to_num(((float(t) - self.t_td) / self.cfg["td_ramp_s"]).clamp(0.0, 1.0), nan=0.0)

    def heights(self, h_lim: torch.Tensor, t: float) -> torch.Tensor:
        """``(N, 6)`` per-leg posture heights at time ``t`` for the ramp's ``h_lim`` ``(N,)``."""
        return h_lim[:, None] + self.weight(t) * self.f_leg + self.i_cl + self.i_h[:, None] + self.p_cl


# ------------------------------------------------------------------------------------------------ the servos
class PrivilegedServo:
    """Rod targets through the true linkage, duty from the inverted law with the true parameters (no delay, no
    sensors). One call per 50 Hz tick: :meth:`duty` for the hips and knees of every env."""

    def __init__(self, linkage, qmap: QMap, kp_per_s: float = PRIV_KP_PER_S, tick_s: float = 0.02,
                 force_ff: str = PRIV_FORCE_FF):
        if force_ff not in PRIV_FORCE_FF_MODES:
            raise ValueError(f"PrivilegedServo: force_ff {force_ff!r} is not one of {PRIV_FORCE_FF_MODES}")
        self.lk, self.qmap, self.kp, self.tick_s = linkage, qmap, float(kp_per_s), float(tick_s)
        self.force_ff = force_ff

    def duty(self, h_now: torch.Tensor, h_next: torch.Tensor, rod_h, rod_k, f_h, f_k, p_h: dict, p_k: dict, cap_h,
             cap_k, hip_pins=None, mount=None) -> dict:
        """``h_now`` / ``h_next``: ``(N, 6)`` per-leg posture heights now and one tick on (the target's rate);
        ``rod_*``: the true rod lengths; ``f_*``: the rods' loads (N, + = the rod pushes); ``p_*``: the laws' true
        parameters; ``cap_*``: the duty caps. The loads enter the inversion only with ``force_ff="measured"``. Returns ``{"hip": duty_for_speed(...), "knee": ..., "rod_h_tgt",
        "rod_k_tgt"}``."""
        th0, tk0 = target_rods(self.lk, self.qmap, h_now, hip_pins, mount)
        th1, tk1 = target_rods(self.lk, self.qmap, h_next, hip_pins, mount)
        out = {"rod_h_tgt": th0, "rod_k_tgt": tk0}
        for name, rod, t0, t1, f, p, cap in (("hip", rod_h, th0, th1, f_h, p_h, cap_h),
                                              ("knee", rod_k, tk0, tk1, f_k, p_k, cap_k)):
            v = (t1 - t0) / self.tick_s + self.kp * (t0 - rod)
            f_ff = f if self.force_ff == "measured" else torch.zeros_like(f)
            out[name] = duty_for_speed(p, v.to(f.dtype), f_ff, cap)
        return out


class PostureServo:
    """Rod targets at q(h) through the nominal pins, rod lengths from the contract's latest board frames (the nominal
    calibration's), duty = gain x rod error outside a dead band (so it jumps from 0 to gain x band at the band's edge,
    0.6 at 200 /m x 3 mm), clamped to the cap; at the 50 Hz tick. PR #52's review asked for the jump to go; smoothed
    (gain x (error - band)), the legs near their targets pushed too weakly to lift the body on the random draws
    (G2 40 % against 64 %), so Nick kept the jump (12-19). ``h`` is either ``h_lim`` ``(N,)`` (the posture-only servo: no floor offsets, no tilt
    integral) or ``(N, 6)`` per-leg heights (the floors variant: the privileged servo's ``TeacherRule.heights``)."""

    def __init__(self, linkage, qmap: QMap, gain_per_m: float = POSTURE_GAIN_PER_M,
                 dead_band_m: float = POSTURE_DEAD_BAND_M):
        self.lk, self.qmap = linkage, qmap
        self.gain, self.band = float(gain_per_m), float(dead_band_m)

    def duty(self, h: torch.Tensor, rod_h_read, rod_k_read, cap_h, cap_k, mount=None) -> dict:
        """``h`` ``(N,)`` or ``(N, 6)``; ``rod_*_read`` ``(N, 6)`` the contract's rods (term order). Nominal pins: the
        servo knows only the calibration."""
        h_leg = h[:, None].expand_as(rod_h_read) if h.dim() == 1 else h
        tgt_h, tgt_k = target_rods(self.lk, self.qmap, h_leg, None, mount)
        out = {"rod_h_tgt": tgt_h, "rod_k_tgt": tgt_k}
        for name, rod, tgt, cap in (("hip", rod_h_read, tgt_h, cap_h), ("knee", rod_k_read, tgt_k, cap_k)):
            err = (tgt - rod).to(rod.dtype)
            raw = torch.where(err.abs() > self.band, self.gain * err, torch.zeros_like(err))
            cap_t = torch.as_tensor(cap, dtype=raw.dtype, device=raw.device)
            out[name] = {"duty": torch.maximum(torch.minimum(raw, cap_t), -cap_t), "saturated": raw.abs() > cap_t}
        return out
