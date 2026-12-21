"""P6b PR 2: what the new bands draw, from the draw code itself (CPU): the share of robots and legs in each likely range,
where the measured hip mount sits, and the whole robot's standing sag.

  KRABBY_LEG_GEOMETRY=hw_2026_11_24_sla08 python band_stats.py OUT.json

SAG. A level body on a flat floor, six legs hanging free and then loaded: each leg takes up its whole lash (hip and knee,
at the toe) and then its spring compresses, so ``sum_i kv_i max(0, s - lash_i) = m g`` gives the body's drop ``s``. The
legs' unloaded toes are at one height: the toe drops, pins and floors that set where each leg starts are left out, and so
are the hip hold's creep and the yaw lash. PR 4 replays the old lowerings against it; nothing here is fitted to them.
"""
import importlib.util
import json
import sys
from pathlib import Path

import torch

HERE = Path(__file__).resolve().parent
TASKS = HERE.parents[3]
MDP = TASKS / "crab_hex_forward_task" / "mdp"
sys.path.insert(0, str(MDP))
import crab_hex_linkage as linkage  # noqa: E402
import hip_pin_dr  # noqa: E402
import slop_dr as sd  # noqa: E402

spec = importlib.util.spec_from_file_location("band_table", HERE.parents[1] / "2026-12-18_p6a2_servos_check/scripts/band_table.py")
BT = importlib.util.module_from_spec(spec)
spec.loader.exec_module(BT)
N, SEED, G, IN = 20000, 4242, 9.81, 25.4
#: Where slop_load_loop.py's robots topple with their hips frozen, at zeta 0.03 (pr2_load_loop.json, ``map_z003``): below
#: each stiffness (N/m), the knee / hip ratio under which any of a corner's 16 did; halfway between the grid's points.
FROZEN_TOPPLES = ((2500, 0.85), (2850, 0.6), (3250, 0.45), (3750, 0.365))
#: the bands before this PR (main at bce378ab), for the same figures beside them
OLD_ENV = {"KRABBY_DR_SLOP_KV": "2500:10000", "KRABBY_DR_SLOP_RATIO": f"{1 / 3!r}:3", "KRABBY_DR_SLOP_ZETA": "0.1:1",
           "KRABBY_DR_SLOP_PLAY": "0:7", "KRABBY_DR_SLOP_YAW": "15:40", "KRABBY_DR_SLOP_HOME_KNEE": "0:20",
           "KRABBY_DR_SLOP_TOE": "0:5.5"}


def pct(x, qs=(0.05, 0.5, 0.95)):
    return [round(float(torch.quantile(x.double().flatten(), q)), 3) for q in qs]


def draws(env):
    sk = BT._load(BT.SLOP_KNOBS, "_bs_slop_knobs")
    s = sd.SlopDR(sk.slop_spec(sk.parse_slop_knobs(env)), N, "cpu", SEED, legs=sd.LEGS, yaw_legs=sd.LEGS, linkage=linkage,
                  geometry="hw_2026_11_24_sla08")
    d = s.draw(N)
    lash = sum(d["play_mm"][:, 6 * j:6 * j + 6] / 1000.0 / s._arm[j].double().cpu().abs() * s._jz[j].double().cpu().abs()
               for j in (0, 1))                                                            # (N, 6) m at the toe
    return d, lash


def sag(kv, lash, mass):
    """The body's drop (m) at ``mass`` (N,) kg, by bisection."""
    lo, hi = torch.zeros(len(mass), dtype=torch.float64), torch.full((len(mass),), 2.0, dtype=torch.float64)
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        low = (kv * (mid[:, None] - lash).clamp_min(0.0)).sum(dim=1) < mass * G
        lo, hi = torch.where(low, mid, lo), torch.where(low, hi, mid)
    return hi


def band(env):
    d, lash = draws(env)
    kv = d["kv"].double()
    robot = kv.log().mean(dim=1).exp()
    g = torch.Generator().manual_seed(SEED)
    mass = 128.0 + 31.3 * torch.rand(N, generator=g, dtype=torch.float64)
    out = {"sag_in_p5_p50_p95": {}, "elastic_only_in_p5_p50_p95": pct(sag(kv, 0 * lash, mass) * 1000 / IN),
           "lash_at_the_toe_in_p5_p50_p95": pct(lash * 1000 / IN)}
    for name, m in (("128-159.3 kg", mass), ("128 kg", torch.full((N,), 128.0, dtype=torch.float64)),
                    ("159.3 kg", torch.full((N,), 159.3, dtype=torch.float64))):
        out["sag_in_p5_p50_p95"][name] = pct(sag(kv, lash, m) * 1000 / IN)
    s = sag(kv, lash, mass) * 1000 / IN
    out["share_of_robots_sagging_under_1p5_in"] = round(float((s < 1.5).double().mean()), 3)
    out["kv_n_per_m_leg_p5_p50_p95"] = pct(kv)
    out["kv_n_per_m_robot_mean_p5_p50_p95"] = pct(robot)
    out["share_kv_4_to_9_kn_per_m"] = {"robots": round(float(((robot >= 4000) & (robot <= 9000)).double().mean()), 3),
                                       "legs": round(float(((kv >= 4000) & (kv <= 9000)).double().mean()), 3)}
    out["within_robot_stiffest_over_softest_p50_max"] = [round(float((kv.max(1).values / kv.min(1).values).median()), 2),
                                                         round(float((kv.max(1).values / kv.min(1).values).max()), 2)]
    ratio = d["ratio"].double()
    lean = ratio.log().mean(dim=1).exp()
    out["ratio_robot_mean_p5_p50_p95"] = pct(lean)
    out["ratio_within_robot_largest_over_smallest_p50_max"] = [round(float((ratio.max(1).values / ratio.min(1).values).median()), 2),
                                                               round(float((ratio.max(1).values / ratio.min(1).values).max()), 2)]
    out["share_of_legs_at_a_bound"] = {k: round(float(((x <= x.min() * (1 + 1e-9)) | (x >= x.max() * (1 - 1e-9))).double().mean()), 3)
                                       for k, x in (("kv", kv), ("ratio", ratio))}
    out["share_of_robots_every_ratio_under_0p5"] = round(float((ratio.max(1).values < 0.5).double().mean()), 3)
    zeta, soft, lo = d["zeta"].double().mean(dim=1), torch.zeros(N, dtype=torch.bool), 0.0
    for hi, r in FROZEN_TOPPLES:
        soft |= (robot >= lo) & (robot < hi) & (lean < r)
        lo = hi
    out["share_where_frozen_hips_topple"] = {"by_stiffness_and_ratio_alone": round(float(soft.double().mean()), 4),
                                             "and_mean_zeta_under_0p3": round(float((soft & (zeta < 0.3)).double().mean()), 5),
                                             "robot_mean_zeta_p1_p5_p50": pct(zeta, (0.01, 0.05, 0.5))}
    play, toe = d["play_mm"], d["toe_in"]
    out["share_play_1_to_5_mm_joints"] = round(float(((play >= 1) & (play <= 5)).double().mean()), 3)
    out["share_play_at_a_bound_joints"] = {"0": round(float((play <= 0.0).double().mean()), 3), "7": round(float((play >= 7.0).double().mean()), 3)}
    toe_lash = lash.double() * 1000 / IN
    out["lash_at_the_toe_in_across_one_robots_legs_p50_p95"] = pct(toe_lash.max(1).values - toe_lash.min(1).values, (0.5, 0.95))
    out["share_zeta_under_0p3_joints"] = round(float((d["zeta"] < 0.3).double().mean()), 3)
    out["toe_drop_in_leg_p5_p50_p95"] = pct(toe)
    out["toe_drop_in_across_one_robots_legs_p50_p95"] = pct(toe.max(1).values - toe.min(1).values, (0.5, 0.95))
    return out


def main():
    out = {"what": " ".join(__doc__.split("\n\n")[0].split()), "n": N, "seed": SEED, "slop_env": BT.SLOP_ENV, "new": band(BT.SLOP_ENV),
           "before": band(OLD_ENV)}
    pk = BT._load(BT.PIN_KNOBS, "_bs_pin_knobs")
    da = BT._load(MDP / "duty_actuator.py", "_bs_duty")
    pins = hip_pin_dr.HipPinDR(dict(pk.DEFAULT_HALF_WIDTHS), N, "cpu", SEED, linkage=linkage)
    pins.reset()
    m, off = hip_pin_dr.MEASURED_MOUNT_2026_12_18, pins.offsets
    out["pins"] = {"corner_margin_deg": round(pins.corner_margin_deg, 1), "corner_window_mm": round(1000 * pins.corner_window_m)}
    for k in ("du", "dd"):
        x = off[:, slice(*hip_pin_dr.DRAW_COLS[k])]
        out["pins"][k] = {"in_p5_p50_p95": pct(x), "measured_in": m[k], "share_of_legs_below_the_measured":
                          round(float((x < m[k]).double().mean()), 3),
                          "across_one_robots_legs_max_in": round(float((x.max(1).values - x.min(1).values).max()), 3)}
    pri = da.MOTOR_PRIORS["sla08"]
    u = torch.rand((N, 6), generator=torch.Generator().manual_seed(SEED), dtype=torch.float64)
    c, lo, hi, _ = pri["f_hold"]
    for name, h in (("new", da.likely_range(u, lo, hi, *pri["f_hold_likely"][:3])), ("before", da.triangular(u, lo, 600.0, hi))):
        out.setdefault("sla08_hold_n", {})[name] = {"p5_p50_p95": pct(h), "share_150_to_600": round(float(
            ((h >= 150) & (h <= 600)).double().mean()), 3), "share_over_650": round(float((h > 650).double().mean()), 3)}
    # creep is drawn per hip: how many of a robot's hips give way at a 740 N stance load
    n = ((torch.rand((N, 6), generator=torch.Generator().manual_seed(SEED + 1), dtype=torch.float64) < pri["creep_p"][0])
         & (da.likely_range(u, lo, hi, *pri["f_hold_likely"][:3]) < 740.0)).sum(dim=1)
    out["hips_that_give_way_at_740_n"] = {"none": round(float((n == 0).double().mean()), 3), "some": round(float(((n > 0) & (n < 6)).double().mean()), 3),
                                          "all": round(float((n == 6).double().mean()), 3)}
    Path(sys.argv[1]).write_text(json.dumps(out, indent=1) + "\n")
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
