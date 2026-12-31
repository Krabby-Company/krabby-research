#!/usr/bin/env python3
"""Step 3: which memory knows how high the stand really is? Fits every design on ``stand_record.py``'s recordings.

  stand_fit.py --train A/rec.pt B/rec.pt ... --test C/rec.pt D/rec.pt --out FILE.json [--long E/rec.pt] [--also F/rec.pt ...]
               [--designs short gru ...] [--steps 2500]

Each design predicts the body's height error (inches) from one network per memory (``memory_designs.py``). It trains on
three camera cases at once: the expected error, double that, and the expected error until both cameras are lost at a random
time between lift-off and 15 s into the hold. Every design tries the same three learning rates with seed 0, scored on
``VAL`` robots kept apart; the best one is then fitted with seeds 1 and 2. The test robots are in no fit.

The camera: a height reading 60 ms late, off by a fixed amount per robot (12 and 5 mm, one standard deviation each) and by
10 mm of noise. The record's events come from what the Orin has: the command's own start and end, and a lift-off seen in
the legs' currents (:func:`seen_lift`), each up to 0.5 s late, the lift-off as much early too.

Scored: a robot counts when the mean error of its answers over 3 s is within 1 inch, at 12-15 s (the yardstick: today's
memory without a camera) and at 57-60 s into the hold. Left out: robots that never lifted, fell or stopped, and those
whose belly is back on the table at either time.
"""
import argparse
import json
import time
from pathlib import Path

import torch

import memory_designs as M

LRS, VAL, CASES = (3e-4, 1e-3, 3e-3), 480, ("expected", "double", "lost", "none")
FIX_M, NOISE_M, LOST_BY_S, EVENT_S, LIFT_AT = (0.012, 0.005), 0.010, 15.0, 0.5, 0.5
AT = {"15": (12, 15), "60": (57, 60), "110": (107, 110), "290": (287, 290)}
CURRENTS = slice(12, 24)                         # in ``body``: hip rods, knee rods, hip and knee currents, tilts, command
dev, HZ = "cuda", M.HZ


def seen_lift(rec):
    """The entry where the legs' mean current, over the last 0.5 s, passes :data:`LIFT_AT` of stall and stays past it for
    0.5 s. Chosen on the dry recording (seed 9000, in no fit): 1.3 s before the true lift-off by the median, from 6.2 s
    before to 0.5 s after it for 8 in 10 robots, seen in 98 %. Early does little harm: the belly is still on the table."""
    load = rec["body"][..., CURRENTS].float().abs().mean(-1)
    load = torch.nn.functional.avg_pool1d(torch.nn.functional.pad(load[:, None], (4, 0), mode="replicate"), 5, 1)[:, 0]
    return first(load > LIFT_AT, 5)


def first(on, run):
    """The first entry of the first ``run`` entries in a row that are on; -1 if none."""
    ok = on.unfold(1, run, 1).all(-1)
    return torch.where(ok.any(1), ok.int().argmax(1), -1)


def good(rec):
    """Robots that lifted, never fell and never stopped."""
    return (rec["lift"] >= 0) & (rec["stop"] < 0) & ~rec["fell"]


def cameras(rec, gen):
    """``(4, N, T, 3)``: the reading ((m - 0.75) / 0.04), valid, and its age (log s), for :data:`CASES`."""
    N, T = rec["h_cam"].shape
    fixed = FIX_M[0] * torch.randn(N, 1, generator=gen) + FIX_M[1] * torch.randn(N, 1, generator=gen)
    noise = NOISE_M * torch.randn(N, T, generator=gen)
    lift, last = rec["lift"].clamp_min(0), rec["top"] + LOST_BY_S * HZ
    gone = lift + torch.rand(N, generator=gen) * (last - lift).clamp_min(0)      # never before lift-off
    since = torch.arange(T)[None] - gone[:, None]
    out = torch.zeros(4, N, T, 3)
    for c, k in enumerate((1.0, 2.0, 1.0)):
        out[c, ..., 0], out[c, ..., 1] = (rec["h_cam"] + k * (fixed + noise) - 0.75) / 0.04, 1.0
    lost = since > 0
    out[2][lost] = 0.0
    out[2, ..., 2] = torch.where(lost, torch.log1p(since.clamp_min(0) / HZ) / 4, 0.0)
    out[3, ..., 2] = torch.log1p(torch.arange(T) / HZ)[None] / 4
    return out


def events(rec, gen):
    N = len(rec["lift"])
    off = lambda lo: torch.randint(lo, int(EVENT_S * HZ) + 1, (N,), generator=gen)
    seen = seen_lift(rec)
    return torch.stack([off(0), torch.where(seen >= 0, (seen + off(-int(EVENT_S * HZ))).clamp_min(0), -1), rec["top"] + off(0)], 1)


def load(paths, seed):
    """One ``M.Data`` of the good robots, and for scoring each robot's true lift-off, top and belly-clear entries."""
    gen = torch.Generator().manual_seed(seed)
    parts, keep_rows = [], []
    for p in paths:
        rec = torch.load(p, map_location="cpu", weights_only=False)
        assert not rec["nan_seen"], p
        parts.append((rec, cameras(rec, gen), events(rec, gen), good(rec)))
    T = max(r["body"].shape[1] for r, *_ in parts)
    grow = lambda x, dim: torch.nn.functional.pad(x, (0, 0) * (x.dim() - 1 - dim) + (0, T - x.shape[dim])) if x.shape[dim] < T else x
    body = torch.cat([grow(r["body"][g], 1) for r, _, _, g in parts])
    cam = torch.cat([grow(c[:, g], 2) for _, c, _, g in parts], 1)
    err = torch.cat([grow(r["err_in"][g], 1) for r, _, _, g in parts])
    clear = torch.cat([grow(r["clear"][g].float(), 1) for r, _, _, g in parts]) > 0
    length, top = (torch.cat([r[k][g] for r, *_, g in parts]) for k in ("length", "top"))
    pins = torch.cat([e[g] for _, _, e, g in parts])
    now, first_q = [], torch.cat([r["first_q"][g] for r, *_, g in parts])
    Q = max(r["now"].shape[1] for r, *_ in parts)
    for r, *_, g in parts:
        v = r["now"][g]
        now.append(torch.nn.functional.pad(v, (0, 0, 0, Q - v.shape[1])) if v.shape[1] < Q else v)
    now = torch.cat(now)
    t = first_q[:, None] + 10 * torch.arange(Q)[None]
    n = torch.arange(len(t))[:, None].expand_as(t)
    ok = t < length[:, None]
    kinds = [k for r, *_, g in parts for k, x in zip(r["kind"], g.tolist()) if x]
    counts = {"robots": sum(len(r["lift"]) for r, *_ in parts), "never lifted": sum(int((r["lift"] < 0).sum()) for r, *_ in parts),
              "stopped": sum(int((r["stop"] >= 0).sum()) for r, *_ in parts), "fell": sum(int(r["fell"].sum()) for r, *_ in parts), "used": len(length)}
    d = M.Data(body, cam, length, pins, n[ok], t[ok], now[ok], torch.zeros(int(ok.sum()), 0), err[n[ok], t[ok]].clamp(-5, 5)[:, None], torch.ones(1))
    d.top, d.clear, d.kinds, d.counts = top.to(dev), clear.to(dev), kinds, counts
    d.err = err.to(dev)
    return d


def window(d, name):
    """Per question: its robot if it falls in window ``name``, else -1; and the robots that count there."""
    a, b = AT[name]
    into = d.q_t - d.top[d.q_n]
    robot = torch.where((into > a * HZ) & (into <= b * HZ), d.q_n, -1)
    e = (d.top[:, None] + torch.arange(a * HZ + 1, b * HZ + 1, device=dev)[None])
    inside = (e < d.length[:, None]).all(1)
    return robot, inside & d.clear.gather(1, e.clamp_max(d.T - 1)).all(1)


def errors(net, d, robots, case, names):
    """Per window, each robot's mean error (in), NaN where it doesn't count."""
    i, p = M.predict(net, d, robots, case)
    miss = p[:, 0] - d.y[i, 0]
    out = {}
    for name in names:
        robot, counts = window(d, name)
        r = robot[i]
        s = torch.zeros(d.N, device=dev).index_add_(0, r.clamp_min(0), torch.where(r >= 0, miss, 0.0))
        k = torch.zeros(d.N, device=dev).index_add_(0, r.clamp_min(0), (r >= 0).float())
        out[name] = torch.where(counts & (k > 0), s / k.clamp_min(1), torch.nan)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--train", nargs="+", required=True)
    ap.add_argument("--test", nargs="+", required=True)
    ap.add_argument("--long", nargs="*", default=[])
    ap.add_argument("--also", nargs="*", default=[])
    ap.add_argument("--designs", nargs="+", default=[*M.DESIGNS, "yardstick"])
    ap.add_argument("--steps", type=int, default=2500)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--headless", action="store_true", help="queue.sh adds it to every run; nothing here has a window")
    a = ap.parse_args()
    d = load(a.train, 1)
    order = torch.randperm(d.N, generator=torch.Generator().manual_seed(7)).to(dev)
    val, train = order[:VAL], order[VAL:]
    d.set_norm(train)
    sets = {"test": load(a.test, 2), **{f"long{i}": load([p], 3) for i, p in enumerate(a.long)},
            **{Path(p).parent.name: load([p], 4) for p in a.also}}
    for s in sets.values():
        s.norm = d.norm
    print("train", d.counts, "| test", sets["test"].counts, flush=True)
    a.out.parent.mkdir(parents=True, exist_ok=True)
    res = {"what": __doc__.split("\n")[0], "args": {k: str(v) for k, v in vars(a).items()}, "counts": {"train": d.counts, **{k: s.counts for k, s in sets.items()}}, "fits": []}
    raw = {}
    for name in a.designs:
        design, cases = ("stand_today", [3]) if name == "yardstick" else (name, [0, 1, 2])
        tries = []
        for lr in LRS:
            tries.append((M.fit(design, d, train, val, lr, 0, a.steps, cases=cases), lr))
        (net, info), lr = min(tries, key=lambda x: x[0][1]["val"])
        for seed in (0, 1, 2):
            if seed:
                net, info = M.fit(design, d, train, val, lr, seed, a.steps, cases=cases)
            row = {**info, "name": name, "lr_val": {str(l): x[1]["val"] for x, l in tries}, "within": {}, "n": {}, "sd_in": {}}
            for key, s in sets.items():
                names = [w for w in AT if bool(window(s, w)[1].any())]
                for c in cases:
                    for w, e in errors(net, s, torch.arange(s.N, device=dev), c, names).items():
                        k, ok = f"{key}/{CASES[c]}/{w}", torch.isfinite(e)
                        row["within"][k], row["n"][k] = float((e[ok].abs() <= 1).float().mean()), int(ok.sum())
                        row["sd_in"][k] = float(e[ok].std())
                        raw[f"{name}/{seed}/{k}"] = e.half().cpu()
            res["fits"].append(row)
            show = {k.split("/", 1)[1]: round(100 * v, 1) for k, v in row["within"].items() if k.startswith("test/") and k.endswith(("/15", "/60"))}
            print(f"{name:12s} seed {seed} lr {lr:g} val {info['val']:.3f} at step {info['best_step']} ({info['s']} s) | {show}", flush=True)
            a.out.with_suffix(".part.json").write_text(json.dumps(res, indent=1) + "\n")
            torch.save(raw, a.out.with_suffix(".pt"))
    a.out.with_suffix(".part.json").rename(a.out)                # only a finished run leaves FILE.json


if __name__ == "__main__":
    t0 = time.time()
    main()
    print("FITTED", round(time.time() - t0), "s", flush=True)
