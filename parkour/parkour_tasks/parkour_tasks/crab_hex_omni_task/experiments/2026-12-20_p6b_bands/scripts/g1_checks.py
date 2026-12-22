#!/usr/bin/env python3
"""P6b PR 4: the numbers behind the record's notes on G1's yaw rows, on what the corrected current reading changes for
the network, and on how G1's instrument reads (review of #67). Checks beside the gate, not part of it: nothing here
changes a verdict. CPU only; reads files.

A. The yaw pulses in large draws, counts read whole: how many robots break away at or before the log, how many can move
   and how far, at the nominal current limit (3.3 mA/mV) and at other true limits.
B. The current reading at the limits training draws, on ``--before`` (main's bands) and on this checkout's: how many
   robots read past the ADC's top, and at what current the network's current input reads full.
C. Run 7's speed read as the log's was, the tool's rule on 2 Hz samples.
D. The other measurement differences between the logs and G1's reading of the model, each applied alone to the
   verdict's 256 robots.

  python g1_checks.py --before <351fa8e2's duty_actuator.py> > ../results/g1/g1_checks.txt
"""
from __future__ import annotations

import argparse
import importlib.util
import json
import math
import sys
from pathlib import Path

import torch

HERE = Path(__file__).resolve().parent
TOOL = HERE.parents[1] / "tools" / "duty_replay.py"
G1_DIR = HERE.parent / "results" / "g1"
FRAME_S, TICK_S = 0.05, 0.02  # TELEMETRY / STATUS period; the host routines' tick (bus_owner.TICK_S)
POT_LAG_S = 0.007  # the pot filter's lag on a ramp: acc += (x - acc) / 8 at 1 kHz (config.c's default shift 3)
SEED = 4242


def _tool():
    spec = importlib.util.spec_from_file_location("duty_replay__g1_checks", TOOL)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod


dr = _tool()
INPUTS = {e["name"]: e for e in json.loads((G1_DIR / "g1_inputs.json").read_text())["entries"]}
VERDICT = {(r["log"], r["item"], r["statistic"].split(" (")[0]): r
           for r in json.loads((G1_DIR / "g1_verdict.json").read_text())["rows"]["final"]}


def limit(da, e) -> float:
    return min(da.VREF_MA_PER_MV * float(e["vref_mv"]) / 1000.0, da.I_LIM_MAX_A)


def sampled(times, series, t):
    """``series`` (``(T, n)``) at each robot's own times ``t`` (``(m, n)``): the last ms step at or before them."""
    i = torch.floor((t - float(times[0])) / 0.001 + 1e-6).long()
    return torch.where(i >= 0, series.gather(0, i.clamp(0, len(times) - 1)).double(), torch.zeros_like(t))


def first_moved(moved, labels):
    """Each robot's label at its first moved sample (inf: never)."""
    out = labels[torch.argmax(moved.to(torch.int8), dim=0)].clone()
    out[~moved.any(dim=0)] = math.inf
    return torch.round(out * 1e4) / 1e4


def pct(x) -> float:
    return 100.0 * float(x.double().mean())


# ------------------------------------------------------------------------------------------------------ A. the yaw
def yaw_draw(da, low: float, n: int):
    """``n`` yaws with ``i_idle``'s low end at ``low``, every other band the file's."""
    prior = da.MOTOR_PRIORS["z5d120"]
    kept = prior["i_idle"]
    prior["i_idle"] = (kept[0], low, *kept[2:])
    try:
        return dr.ensemble_draw(da, "yaw", n, SEED)
    finally:
        prior["i_idle"] = kept


def yaw_pulse(da, params, k: int, lim: float, phases: int, delay: float = 0.0, batch: int = 20000):
    """Pulse ``k``, read ``delay`` s before the log's stamps: the log's breakaway; per phase draw the shares (%) that
    broke away strictly before, and at or before, it; one draw's whole-count travel; and the share at or before it with
    the travel read as a fraction from 0, as G1 did before the review of #67."""
    e = INPUTS["yaw_m1_2026_12_17"]
    pl, count = e["pulses"][k], [tuple(x) for x in e["count"]]
    t0, t1 = pl["t0"], pl["t1"] + dr.SETTLE_S
    at = [t for t, _ in count if t0 < t <= t1]
    stream = [tuple(x) for x in e["duty"] if t0 - 1e-6 <= x[0] <= t1]
    n, seen, end = params["v_max"].shape[0], [], []
    for b in range(0, n, batch):
        times, prog, _ = dr._drive(da, {q: v[b:b + batch] for q, v in params.items()}, lim, stream, t0 - 0.02,
                                   t1 + 0.02, 1.0 / e["counts_per_unit"], 1 if pl["duty"] > 0 else -1)
        seen.append(dr._at_times(times, prog, [t - delay for t in at]))
        end.append(dr._at_times(times, prog, [t1])[0])
    seen, end = torch.cat(seen, 1), torch.cat(end)
    labels, log = torch.tensor(at, dtype=torch.float64) - t0, dr.breakaway(count, t0, e["still_counts"])
    gen, shares = torch.Generator().manual_seed(SEED), []
    for _ in range(phases):
        phase = torch.rand(n, generator=gen, dtype=torch.float64)
        first = first_moved(dr._whole_counts(seen, phase) > e["still_counts"], labels)
        shares.append((pct(first < log), pct(first <= log)))
    fraction = pct(first_moved(seen.abs() > e["still_counts"], labels) <= log)
    return log, shares, dr._whole_counts(end, phase), fraction


def missed(share: float, n: int = dr.G1_ROBOTS) -> float:
    """How often (%) an ``n``-robot ensemble puts the log under its p5 when ``share`` % of robots are at or below it."""
    need, q = math.floor(0.05 * (n - 1)) + 2, share / 100.0  # the interpolated p5 lies above the 13th smallest
    return 100.0 * sum(math.comb(n, j) * q ** j * (1.0 - q) ** (n - j) for j in range(need))


def part_a(da):
    nominal = limit(da, INPUTS["yaw_m1_2026_12_17"])
    logged = {k: int(VERDICT[("yaw_m1_2026_12_17", item, "count change")]["log_value"])
              for k, item in enumerate(("pulse 1 (-0.15, 0.50 s)", "pulse 2 (+0.15, 0.50 s)"))}
    print(f"A1. 100,000 yaws, whole counts (10 phase draws), at the nominal limit {nominal:.3f} A")
    for low in (0.15, 0.10):
        params = yaw_draw(da, low, 100000)
        can = params["i_idle"][:, 0] < nominal
        for k in (0, 1):
            log, shares, travel, fraction = yaw_pulse(da, params, k, nominal, 10)
            _, late, _, _ = yaw_pulse(da, params, k, nominal, 10, delay=0.002)
            rng = lambda sh, j: f"{min(x[j] for x in sh):.2f}-{max(x[j] for x in sh):.2f} %"  # noqa: E731
            q = torch.quantile(travel[can], torch.tensor([0.05, 0.5, 0.95], dtype=torch.float64)).tolist()
            mean = sum(x[1] for x in shares) / len(shares)
            print(f"  i_idle from {low:.2f} A, pulse {k + 1}, breakaway: before the log's {log} s {rng(shares, 0)}, at "
                  f"or before it {rng(shares, 1)} ({rng(late, 1)} with 2 ms of message delay; {fraction:.2f} % read as "
                  f"a fraction from 0); a {dr.G1_ROBOTS}-robot draw then misses {missed(mean):.0f} % of the time "
                  f"({missed(fraction):.0f} % read as a fraction)")
            print(f"    travel: {pct(~can):.1f} % can't move; the rest p5/p50/p95 {q[0]:.0f}/{q[1]:.0f}/{q[2]:.0f} "
                  f"counts, {pct(travel[can] <= logged[k]):.1f} % at or below the log's {logged[k]}")
    e = INPUTS["yaw_m1_2026_12_17"]
    for k, pl in enumerate(e["pulses"]):
        ma = [c for t, c in e["current"] if pl["t0"] <= t <= pl["t1"]]
        print(f"  the board's reading during pulse {k + 1}: {min(c for c in ma if c > 0):.0f}-{max(ma):.0f} mA")
    print("A2. 20,000 yaws, whole counts, + pulse: breakaway at or before the log, by the true current limit")
    for low, lims in ((0.15, (nominal, 0.5, 0.66, 0.84, 1.0)), (0.25, (0.66, 0.84, 1.0))):
        params = yaw_draw(da, low, 20000)
        for lim in lims:
            _, shares, travel, _ = yaw_pulse(da, params, 1, lim, 1)
            can = params["i_idle"][:, 0] < lim
            print(f"  i_idle from {low:.2f} A, limit {lim:.3f} A: {shares[0][1]:.1f} %; {pct(~can):.1f} % can't move; "
                  f"the rest's median travel {float(travel[can].median()):.0f} counts")


# ------------------------------------------------------------------------------------------------- B. the reading
def part_b(da, before):
    """The network's current input is the reading over the calibration's stall reading (``stall_reading_ma``; both go
    through the ADC), held at 1; here without the calibration's own error. The yaw's current isn't an input."""
    n, co = 20000, dr._load("contract_obs__g1_checks", dr.FWD_MDP / "contract_obs.py")
    top = co.ADC_MAX * co.MA_NUM / co.MA_DEN / 1000.0
    print(f"B. {n} robots at the current limits training draws; the ADC's top reads {top:.3f} A")
    for name, mod in (("before (main)", before), ("final", da)):
        for typ in ("hip", "knee", "yaw"):
            p = dr.ensemble_draw(mod, typ, n, SEED)
            line = f"  {name}, {typ}: {pct(p['i_lim'] * p['read_scale'] > top):.1f} % read past the top at their limit"
            if typ == "yaw":
                print(line + "; not an input")
                continue
            stall = torch.minimum(p["i_lim"], p["i_idle"] + p["f_stall"] / p["k_f"])  # the most it can draw
            full = co.stall_reading_ma(p) / 1000.0 / p["read_scale"]  # the true current that reads the stall reading
            q = torch.quantile((full / p["i_lim"])[:, 0], torch.tensor([0.05, 0.5, 0.95], dtype=torch.float64)).tolist()
            print(f"{line}; the input reads full at {100 * q[1]:.0f} % of the true limit (median; p5-p95 "
                  f"{100 * q[0]:.0f}-{100 * q[2]:.0f} %), in {pct(full < 0.995 * stall):.1f} % of robots because the "
                  "ADC tops out")


# ------------------------------------------------------------------------------------- C, D. the instrument's reading
def row_of(e, item, stat, ensemble):
    """The committed row and its value read against ``ensemble`` instead."""
    old = VERDICT[(e["name"], item, stat)]
    return old, dr.verdict_row(e["name"], item, stat, old["unit"], old["log_value"], ensemble)


def pulses(da, when, only=None):
    """Every pulse row of the entries in ``only`` re-read with its samples at ``when(entry, pulse, times)``."""
    out = []
    for e in INPUTS.values():
        if not e["pulses"] or (only and not only(e)):
            continue
        params = dr.ensemble_draw(da, dr.G1_TYPE[e["motor"]], dr.G1_ROBOTS, SEED)
        phase = torch.rand(dr.G1_ROBOTS, generator=torch.Generator().manual_seed(SEED), dtype=torch.float64)
        for k, pl in enumerate(e["pulses"]):
            t0, t1, t2 = pl["t0"], pl["t1"], pl["t1"] + dr.SETTLE_S
            item = f"pulse {k + 1} ({pl['duty']:+.2f}, {t1 - t0 + 0.02:.2f} s)"
            stream = [tuple(x) for x in e["duty"] if t0 - 1e-6 <= x[0] <= t2]
            times, prog, read = dr._drive(da, params, limit(da, e), stream, t0 - 0.02, t2 + 0.02,
                                          1.0 / e["counts_per_unit"], 1 if pl["duty"] > 0 else -1)
            at = [t for t, _ in e["count"] if t0 < t <= t2]
            st = [t for t, _ in e["current"] if t0 + dr.CURRENT_SKIP_S <= t <= t1]
            whole = lambda t: dr._whole_counts(sampled(times, prog, when(e, pl, t)), phase)  # noqa: E731,B023
            out.append(row_of(e, item, "count change", whole([t2])[0]))
            out.append(row_of(e, item, "mean current reading",
                              sampled(times, read, when(e, pl, st, False)).mean(dim=0)))
            out.append(row_of(e, item, "breakaway",
                              first_moved(whole(at) > e["still_counts"], torch.tensor(at, dtype=torch.float64) - t0)))
    return out


def later(shift):
    """Samples taken ``shift(entry, is_count)`` s before their stamps."""
    return lambda e, pl, t, count=True: (torch.tensor(t, dtype=torch.float64).reshape(-1, 1)
                                         - shift(e, count)).expand(-1, dr.G1_ROBOTS)


def by_frame(e, pl, t, count=True):
    """A commissioning trace's rows at the frames' own times: a row is printed at the first 20 ms tick after its 50 ms
    frame, so the printed ticks bracket the frames' phase; each robot's is drawn inside that bracket."""
    rel = [x - pl["t0"] for x, _ in e["count"] if pl["t0"] < x <= pl["t1"] + dr.SETTLE_S]
    index = lambda x: round((x - rel[0]) / FRAME_S)  # noqa: E731
    lo, hi = max(x - TICK_S - FRAME_S * index(x) for x in rel), min(x - FRAME_S * index(x) for x in rel)
    lo, hi = min(lo, hi), max(lo, hi)  # they meet at a tick's edge
    a = lo + (hi - lo) * torch.rand(dr.G1_ROBOTS, generator=torch.Generator().manual_seed(7), dtype=torch.float64)
    ts = torch.tensor(t, dtype=torch.float64).reshape(-1, 1)
    if len(t) == 1 and t[0] - pl["t0"] > rel[-1]:
        return ts.expand(-1, dr.G1_ROBOTS)  # the end of the settle, after the last printed row
    return pl["t0"] + a + FRAME_S * torch.tensor([index(x - pl["t0"]) for x in t], dtype=torch.float64).reshape(-1, 1)


def leg_drive(da, e, lg, extra_counts=20.0):
    params = dr.ensemble_draw(da, dr.G1_TYPE[e["motor"]], dr.G1_ROBOTS, SEED)
    travel, s = abs(lg["end"] - lg["start"]), 1 if lg["duty"] > 0 else -1
    t0, t1 = lg["t0"], lg["t1"]
    if lg["outcome"] in ("STOP", "stick released"):
        stream, t_end, until = [tuple(x) for x in e["duty"] if t0 - 1e-6 <= x[0] <= t1 + 1e-6], t1 + 0.3, None
        stream += [(t1 + 0.02, 0.0)]
    else:
        t_end = t0 + dr.G1_EXTEND * (t1 - t0)
        stream = [(t0 + 0.02 * j, lg["duty"]) for j in range(int((t_end - t0) / 0.02) + 1)]
        until = lambda pr: bool((pr >= travel + extra_counts).all())  # noqa: E731
    phase = torch.rand(dr.G1_ROBOTS, generator=torch.Generator().manual_seed(SEED), dtype=torch.float64)
    item = f"{'+' if s > 0 else '-'} leg ({lg['duty']:+.2f}, {lg['start']} -> {lg['end']})"
    return params, travel, item, phase, dr._drive(da, params, limit(da, e), stream, t0 - 0.02, t_end,
                                                  1.0 / e["counts_per_unit"], s, until=until)


def rule(t, counts, travel):
    """The tool's 10-90 % rule on each robot's samples ``counts`` (``(m, n)``) at times ``t`` (``(m,)``)."""
    past = lambda share: t[torch.argmax((counts >= share * travel).to(torch.int8), dim=0)]  # noqa: E731
    dt = past(0.9) - past(0.1)
    return torch.where(dt > 0, 0.8 * travel / dt.clamp_min(1e-9), torch.zeros_like(dt))


def part_c(da):
    e = INPUTS["p3a_s1_run7_yh8_y13"]
    lg = e["legs"][0]
    _, _, item, phase, (times, prog, _) = leg_drive(da, e, lg)
    seg = [(t, c) for t, c in e["count"] if lg["t0"] - 0.05 <= t <= lg["t1"] + 0.3]
    t = torch.tensor([x for x, _ in seg], dtype=torch.float64)
    c = torch.tensor([abs(x - seg[0][1]) for _, x in seg], dtype=torch.float64)
    slope = float(((t - t.mean()) * (c - c.mean())).sum() / ((t - t.mean()) ** 2).sum())
    seen = dr._whole_counts(dr._at_times(times, prog, t.tolist()), phase)
    seen = seen - seen[:1]
    old, new = row_of(e, item, "mid-stroke speed", rule(t, seen, seen[-1]))
    print(f"C. run 7: the tool's rule on its 2 Hz samples reads {old['log_value']} counts/s, the samples' own slope is "
          f"{slope:.1f} (ratio {old['log_value'] / slope:.3f}); pct {old['percentile']} as G1 has it, "
          f"{new['percentile']} with every robot read by the same rule at the same times")


def tell(what, pairs):
    """The judged rows' largest move in percentile and any that goes in or out."""
    pairs = [(o, n) for o, n in pairs if not o["not_judged"]]
    old, new = max(pairs, key=lambda r: abs(r[1]["percentile"] - r[0]["percentile"]))
    flips = [f"{o['log']} {o['item']} {o['statistic']}" for o, n in pairs if o["inside"] != n["inside"]]
    print(f"  {what}: {len(pairs)} rows, largest move {old['log']} {old['item']} {old['statistic'].split(' (')[0]} pct "
          f"{old['percentile']} -> {new['percentile']}; rows that go in or out: {flips or 'none'}")


def part_d(da):
    same = pulses(da, later(lambda e, count: 0.0))
    assert all(o["percentile"] == n["percentile"] and o["inside"] == n["inside"] for o, n in same), "not G1's own rows"
    print(f"D. The verdict's {dr.G1_ROBOTS} robots, one difference at a time ({len(same)} pulse rows reproduce the "
          "verdict's with none applied)")
    commission = lambda e: "commission" in e["name"]  # noqa: E731
    tell("commissioning rows at their frames' times, not the 20 ms ticks they are stamped with",
         pulses(da, by_frame, commission))
    pot = lambda s: later(lambda e, count: s if e["feedback"] == "pot" and count else 0.0)  # noqa: E731
    ps4 = lambda s: [leg_breakaway(da, INPUTS["p3a_s1_stick_ps4_sla08"], s)]  # noqa: E731
    tell(f"the pot filter's {POT_LAG_S * 1000:.0f} ms lag", pulses(da, pot(POT_LAG_S), lambda e: e["feedback"] == "pot")
         + ps4(POT_LAG_S))
    for ms in (1, 2, 5):
        tell(f"command and frame latency, {ms} ms", pulses(da, later(lambda e, count: ms / 1000.0))  # noqa: B023
             + ps4(ms / 1000.0))
    legs = [(e, lg) for e in INPUTS.values() for lg in e["legs"] if lg["speed_cps"] is not None]
    ticks = [leg_ticks(da, e, lg) for e, lg in legs]
    short = [r for r, (_, lg) in zip(ticks, legs) if abs(lg["end"] - lg["start"]) < 100]
    tell("stroke speeds on 20 ms ticks holding the newest 50 ms frame", [r for r in ticks if r not in short])
    tell("the same, the leg under 100 counts", short)
    for name in ("p3a_s1_stick_ps2_sla08", "p3a_s1_stick_ps4_sla08"):
        e = INPUTS[name]
        kept, still = running_movers(da, e)
        tell(f"running reading without the {still} robots that never move", [kept])


def leg_breakaway(da, e, shift):
    lg = e["legs"][0]
    _, _, item, phase, (times, prog, _) = leg_drive(da, e, lg)
    at = [t for t, _ in e["count"] if lg["t0"] < t <= lg["t1"]]
    ts = (torch.tensor(at, dtype=torch.float64) - shift).reshape(-1, 1).expand(-1, dr.G1_ROBOTS)
    moved = dr._whole_counts(sampled(times, prog, ts), phase) > e["still_counts"]
    return row_of(e, item, "breakaway", first_moved(moved, torch.tensor(at, dtype=torch.float64) - lg["t0"]))


def leg_ticks(da, e, lg):
    _, travel, item, phase, (times, prog, _) = leg_drive(da, e, lg)
    tau = FRAME_S * torch.rand(dr.G1_ROBOTS, generator=torch.Generator().manual_seed(11), dtype=torch.float64)
    tick = torch.arange(int((float(times[-1]) - lg["t0"]) / TICK_S) + 1, dtype=torch.float64) * TICK_S
    frame = tau + FRAME_S * torch.floor((tick.reshape(-1, 1) - tau) / FRAME_S + 1e-9)
    speed = rule(tick, dr._whole_counts(sampled(times, prog, lg["t0"] + frame), phase), travel)
    return row_of(e, item, "mid-stroke speed", torch.round(speed * 10.0) / 10.0)


def running_movers(da, e):
    """The running-reading row again, without the robots whose idle current is at or over the limit."""
    got, verdict_row = [], dr.verdict_row
    dr.verdict_row = lambda *a, **kw: got.append(a) or verdict_row(*a, **kw)
    try:
        dr.g1_entry(da, e)
    finally:
        dr.verdict_row = verdict_row
    a = next(x for x in got if x[2].startswith("running current"))
    moves = dr.ensemble_draw(da, dr.G1_TYPE[e["motor"]])["i_idle"][:, 0] < limit(da, e)
    return row_of(e, a[1], "running current reading", a[5][moves]), int((~moves).sum())


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--before", required=True, help="main's duty_actuator.py at 351fa8e2 (read scale 1-3)")
    a = ap.parse_args()
    da = dr._load("duty_actuator__g1_checks", dr.DUTY_PY)
    part_a(da)
    part_b(da, dr._load("duty_actuator__g1_checks_before", Path(a.before)))
    part_c(da)
    part_d(da)


if __name__ == "__main__":
    main()
