#!/usr/bin/env python3
"""P6c PR 2: trains the stand network by sn3's method (``2026-12-09_sn3_real_stand/scripts/sn3_train.py``), on
``check_rise.py``'s own rise loop.

One round: 960 new random robots, tables and spots rise once. Each robot is driven the whole round by the teacher (the
privileged servo) or by the network; the teacher's share falls from 1 to 0 over the first third of the rounds. Every
tick is labelled with the duty the privileged servo would have sent, whoever drives, and the network learns those
labels from a sample of every round so far. Rows of robots that have fallen stay in, as in sn3's.

  run under the shared GPU lock: python train.py --out DIR --rounds 20 --score-every 10 --headless

``--start CKPT --first-round R`` fine-tunes a checkpoint trained before the knee's bands widened on 12-27
(``2026-12-27_p6c_knee_range``): it plays rounds R to ``--rounds`` with those rounds' learning rate, teacher's share and
holds. The network's knee-limit inputs are switched off for good (``stand_net.switch_off``) and its standardisation is
kept. The buffer starts empty, so the first ``COLLECT_ROUNDS`` rounds only fill it.

Writes ``train_log.jsonl`` (a line a round), ``model_R.pt`` at every scoring and ``model_last.pt`` after every round.
Each scoring is ``check_rise.py --servo net`` on seed 4245, in a process of its own (the terrain mesh depends on the
seed); it runs under this process's GPU lock.
"""
from __future__ import annotations

import argparse
import hashlib
import importlib.util
import json
import math
import os
import statistics
import subprocess
import sys
import time
from pathlib import Path

ENV = dict(os.environ)                  # for the scoring runs: as it was before Isaac changed it
HERE = Path(__file__).resolve().parent
CHECK_RISE = HERE.parents[1] / "2026-12-18_p6a2_servos_check/scripts/check_rise.py"
SCORE_SEED, BAR_SEEDS = 4245, (4242, 4243, 4244)
ROBOTS = 960
#: seconds: the hold at the start height (a third of the robots) and at the top; every fourth round, all at the top
START_HOLD_S, START_HOLD_SHARE, HOLD_S, LONG_HOLD_S = (1.0, 5.0), 1.0 / 3.0, (5.0, 15.0), 45.0
PHASES = ("start_hold", "before_lift_off", "rising", "hold")
#: sn3's: the share of ticks stored, the rows kept, and the cap between the phases' loss weights
KEEP, BUFFER_ROWS, WEIGHT_MAX = 0.25, 1_500_000, 20.0
HELD_OUT = 0.1                          # of each round's robots: never trained on, their loss logged
LR, BATCH, STEPS = 3e-4, 8192, 1000     # a round's learning steps; the rate falls on a cosine over the whole run
COLLECT_ROUNDS = 4                      # a fine-tune's rounds before it learns: P6c's buffer was full after 4
#: the label's servo: a gentler gain than the teacher's 35/s, and sums that unwind (RECORD.md, PR 2)
LABEL = ("--kp", "20", "--unwind-s", "4")
#: the position-holding controller's numbers on seed 4245 (the plan's): a score beats it on all three
REFERENCE = {"lifted_within_1in": 202, "falls": 19, "unloaded": 42}


def load_module(path: Path, name: str):
    spec = importlib.util.spec_from_file_location(name, str(path))
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


def main_memory_gb() -> float:
    """This process's main memory now: the buffer is most of it, so it should stay flat."""
    return int(Path("/proc/self/statm").read_text().split()[1]) * os.sysconf("SC_PAGE_SIZE") / 1e9


# ---------------------------------------------------------------------------------------------- learning
class Buffer:
    """A uniform sample of every row added so far (sn3's reservoir), in main memory."""

    def __init__(self, torch, width: int, seed: int):
        self.t, self.gen = torch, torch.Generator().manual_seed(seed)
        self.obs = torch.zeros((BUFFER_ROWS, width))
        self.label = torch.zeros((BUFFER_ROWS, 12))
        self.phase = torch.zeros(BUFFER_ROWS, dtype=torch.long)
        self.n = self.seen = 0

    def add(self, obs, label, phase) -> None:
        t = self.t
        obs, label, phase = obs.cpu(), label.cpu(), phase.cpu()
        k = min(BUFFER_ROWS - self.n, len(obs))
        slot, take = t.arange(self.n, self.n + k), t.arange(k)
        rest = t.arange(k, len(obs))
        if len(rest):
            # row number m of all rows seen replaces a random stored one with the chance BUFFER_ROWS / m
            nth = self.seen + 1 + rest.double()
            rest = rest[t.rand(len(rest), generator=self.gen, dtype=t.float64) < BUFFER_ROWS / nth]
            slot = t.cat([slot, t.randint(0, BUFFER_ROWS, (len(rest),), generator=self.gen)])
            take = t.cat([take, rest])
            # a slot drawn twice keeps the later row: written together, the two rows mix, or trade labels
            last = dict(zip(slot.tolist(), take.tolist()))
            slot, take = (t.tensor(list(x), dtype=t.long) for x in (last, last.values()))
        self.obs[slot], self.label[slot], self.phase[slot] = obs[take], label[take], phase[take]
        self.n += k
        self.seen += len(obs)

    def phase_weights(self):
        """An equal share of the loss for each phase, no weight over ``WEIGHT_MAX`` times the smallest (sn3's)."""
        t = self.t
        count = t.bincount(self.phase[:self.n], minlength=len(PHASES)).double()
        w = t.where(count > 0, count.sum() / (len(PHASES) * count.clamp_min(1.0)), t.zeros_like(count))
        return t.minimum(w, w[w > 0].min() * WEIGHT_MAX).float()

    def sample(self, n: int):
        i = self.t.randint(0, self.n, (n,), generator=self.gen)
        return self.obs[i], self.label[i], self.phase[i]


def standardise(net, reading: list, obs) -> None:
    """Fix the network's input standardisation from these rows (the first round's, all teacher-driven). A past value gets
    its own reading's mean and spread now (``reading``: ``stand_net.readings``'s list): 40 s back, the first round holds
    little but copies of the start, whose spread says nothing about a later round's."""
    n = max(reading) + 1
    assert len(reading) == obs.shape[1], (len(reading), obs.shape)
    net.mean[:] = obs[:, :n].mean(dim=0)[reading].to(net.mean)
    net.spread[:] = (obs[:, :n].std(dim=0) + 0.001)[reading].to(net.spread)


def add_up(torch, sums, squared, phase):
    """``sums`` (each phase's summed squared duty error; its rows) with these rows added."""
    return sums + torch.stack([torch.bincount(phase, weights=squared.double(), minlength=len(PHASES)),
                               torch.bincount(phase, minlength=len(PHASES)).double()])


def means(sums) -> dict:
    return {name: e / n if n else None for name, e, n in zip(PHASES, *sums.tolist())}


def learn(torch, net, opt, buf: Buffer, steps: int, first: int, total: int, dev) -> dict:
    """``steps`` steps, the first of them number ``first`` of the run's ``total``; the training loss per phase."""
    weights = buf.phase_weights().to(dev)
    sums = torch.zeros((2, len(PHASES)), dtype=torch.float64, device=dev)
    net.train()
    for k in range(first, first + steps):
        for group in opt.param_groups:
            group["lr"] = LR * 0.5 * (1.0 + math.cos(math.pi * k / total))
        obs, label, phase = (x.to(dev) for x in buf.sample(BATCH))
        squared = ((net(obs) - label) ** 2).mean(dim=1)
        w = weights[phase]
        opt.zero_grad(set_to_none=True)
        ((w * squared).sum() / w.sum()).backward()
        torch.nn.utils.clip_grad_norm_(net.parameters(), 1.0)
        opt.step()
        sums = add_up(torch, sums, squared.detach(), phase)
    net.eval()
    return means(sums)


def held_out_loss(torch, net, rows: list, dev) -> dict:
    """The loss per phase on ``rows`` (``[(obs, label, phase), ...]``), robots the network never trained on."""
    sums = torch.zeros((2, len(PHASES)), dtype=torch.float64, device=dev)
    obs, label, phase = (torch.cat(x) for x in zip(*rows))
    with torch.no_grad():
        for i in range(0, len(obs), 65536):
            o, y, p = (x[i:i + 65536].to(dev) for x in (obs, label, phase))
            sums = add_up(torch, sums, ((net(o) - y) ** 2).mean(dim=1), p)
    return means(sums)


# ---------------------------------------------------------------------------------------------- one round
def summary(gates, rows: list) -> dict:
    """The bar's counts over the random robots, the falls over every row, and how often the duties reverse in the hold
    (over the random robots that lifted, as in PR 1's gain test)."""
    rand = [e for e in rows if e["kind"] == "random"]
    rev = [e["hold_reversals_per_s"] for e in rand if e["rocking"]]
    return {**gates.counts(rand), "falls": sum(e["G4_fell"] for e in rows),
            "reversals_per_s_mean": statistics.mean(rev) if rev else None,
            "reversals_per_s_median": statistics.median(rev) if rev else None}


def play_round(CR, net, r: int, seed: int, teacher_share: float, gen, buf: Buffer) -> tuple[list, dict]:
    """Round ``r``: the rise of ``seed``'s robots. Its rows go to ``buf``, a tenth of the robots' to the list returned."""
    torch, dev, N = CR.torch, CR.dev, CR.N

    def uniform(lo, hi):
        return lo + (hi - lo) * torch.rand(N, generator=gen)

    teacher = (torch.rand(N, generator=gen) < teacher_share).to(dev)
    waits = torch.rand(N, generator=gen) < START_HOLD_SHARE
    start_hold = torch.where(waits, uniform(*START_HOLD_S), torch.zeros(N)).to(dev)
    hold = (torch.full((N,), LONG_HOLD_S) if r % 4 == 2 else uniform(*HOLD_S)).to(dev)
    held_out = torch.zeros(N, dtype=torch.bool)
    held_out[torch.randperm(N, generator=gen)[:round(HELD_OUT * N)]] = True
    held_out = held_out.to(dev)
    held_rows = []
    dead_zone = CR.co.STOP_BITS["hip_pot_dead_zone"]
    ticks = {"bits": torch.zeros(64, dtype=torch.long, device=dev), "over": 0, "missed": 0, "stored": 0}
    prev_used = torch.zeros(N, dtype=torch.bool, device=dev)
    i_h, at_clamp = torch.zeros(N, device=dev), torch.zeros(N, dtype=torch.bool, device=dev)
    full, held = torch.zeros(2, device=dev), torch.zeros((), device=dev)    # the network's robots, lifted, in the hold
    finite = torch.ones((), dtype=torch.bool, device=dev)

    @torch.no_grad()
    def driver(obs, s):
        nonlocal prev_used, i_h, at_clamp, finite, full, held
        label = torch.cat(s["label"], dim=1).float()
        duty = label
        if not bool(teacher.all()):                     # the first round's network has no standardisation yet
            out = net(obs)
            finite = finite & torch.isfinite(out).all()
            duty = torch.where(teacher[:, None], label, torch.cat(CR.SN.capped(out, s["cap_h"], s["cap_k"]), dim=1))
        # the rows: powered ticks whose inputs the robot would drive on. A dead-zone tick stays in (the plan); so does
        # one the bus owner then missed: the miss is drawn after the observation, which is what the robot reads
        on = s["phase"] < 2
        used = on & ((s["bits"] & ~dead_zone) == 0)
        ticks["bits"] += torch.bincount(s["bits"][on], minlength=64)
        ticks["over"] += (~on).sum()
        ticks["missed"] += (CR.contract.last_missed & prev_used).sum()
        prev_used = used
        phase = torch.where(s["t"] < start_hold, 0, torch.where(s["phase"] == 1, 3, torch.where(s["lifted"], 2, 1)))
        mine = (phase == 3) & s["lifted"] & ~teacher
        full = full + torch.stack([(x.abs() >= cap - 1e-6)[mine].float().mean(dim=1).sum()
                                   for x, cap in zip(s["label"], (s["cap_h"], s["cap_k"]))])
        held = held + mine.sum()
        keep = used & (torch.rand(N, device=dev) < KEEP)
        ticks["stored"] += keep.sum()
        rows = [x[keep & ~held_out] for x in (obs, label, phase)]
        buf.add(*rows)
        held_rows.append([x[keep & held_out].cpu() for x in (obs, label, phase)])
        i_h = torch.where(on, s["teacher"].i_h, i_h)
        at_clamp = at_clamp | (on & (s["teacher"].i_h >= s["teacher"].cfg["h_max_m"] - 1e-6))
        return duty[:, :6], duty[:, 6:]

    rnd = CR.rise(seed, driver, hold_s=hold, start_hold_s=start_hold)
    bits = ticks["bits"].tolist()
    who = teacher.tolist()
    left_out = {name: sum(n for b, n in enumerate(bits) if b & v)
                for name, v in CR.co.STOP_BITS.items() if v != dead_zone}
    mm = 1000.0 * i_h
    return held_rows, {
        "round": r, "seed": seed, "teacher_share": teacher_share, "hold_s": LONG_HOLD_S if r % 4 == 2 else list(HOLD_S),
        "rise_s": rnd["wall_s"], "nan": rnd["nan_seen"] or not bool(finite),
        "ticks": {"used": sum(n for b, n in enumerate(bits) if not b & ~dead_zone), "stored": int(ticks["stored"]),
                  "used_in_dead_zone": bits[dead_zone], "used_then_missed": int(ticks["missed"]),
                  "left_out": {"after_the_hold": int(ticks["over"]), **left_out}},
        "teacher_height_correction_mm": {"median": float(mm.median()), "largest": float(mm.max()),
                                         "ever_at_clamp": int(at_clamp.sum()),
                                         "ever_at_clamp_net_driven": int((at_clamp & ~teacher).sum())},
        "label_at_full_power_net_driven_hold": dict(zip(("hip", "knee"), (full / held.clamp_min(1)).tolist())),
        "teacher_drove": summary(CR.GATES, [e for e, w in zip(rnd["rows"], who) if w]),
        "net_drove": summary(CR.GATES, [e for e, w in zip(rnd["rows"], who) if not w])}


# ---------------------------------------------------------------------------------------------- scoring and stopping
def score(gates, ckpt: Path, out: Path) -> dict:
    """``ckpt`` on seed 4245, as the references were scored."""
    out.mkdir(parents=True, exist_ok=True)
    with open(out / "kit.log", "w") as log:
        subprocess.run([sys.executable, "-B", str(CHECK_RISE), "--servo", "net", "--ckpt", str(ckpt), "--slop",
                        *LABEL, "--repeats", "4", "--seed", str(SCORE_SEED), "--out", str(out), "--headless"],
                       env=ENV, cwd=out, stdout=log, stderr=subprocess.STDOUT, timeout=1800)
    d = json.loads((out / "check.json").read_text())        # Isaac can end well after an error: no file, no score
    s = {**summary(gates, d["rows"]), "nan_seen": d["nan_seen"], "dead_zone_robots": d["dead_zone_robots"]}
    if d["bar"] is not None:
        s.update({k: d["bar"][k] for k in ("falls_by_kind", "past_15deg")})
    s["beats_reference"] = (d["bar"] is not None and s["lifted_within_1in"] > REFERENCE["lifted_within_1in"]
                            and s["falls"] < REFERENCE["falls"] and s["unloaded"] < REFERENCE["unloaded"])
    return s


def falling_back(scores: list, alone: float) -> bool:
    """Some score has beaten the position-holding controller and the last two, both from after round ``alone`` (from
    where the network drives every robot), haven't. ``scores``: ``[(round, beat), ...]``."""
    last = scores[-2:]
    return any(beat for _, beat in scores) and len(last) == 2 and all(r > alone and not beat for r, beat in last)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True, type=Path)
    ap.add_argument("--rounds", type=int, required=True)
    ap.add_argument("--score-every", type=int, required=True)
    ap.add_argument("--seed", type=int, default=100_000, help="the terrain mesh's; round r draws from seed + r")
    ap.add_argument("--start", type=Path, default=None, help="fine-tune this checkpoint")
    ap.add_argument("--first-round", type=int, default=1, help="the round a fine-tune starts at, of --rounds")
    args, isaac = ap.parse_known_args()
    if (args.start is None) != (args.first_round == 1):
        ap.error("--start and --first-round go together")
    seeds = range(args.seed, args.seed + args.rounds + 1)
    assert not set(seeds) & {SCORE_SEED, *BAR_SEEDS}, "a scoring seed"
    sys.argv = [str(CHECK_RISE), "--out", str(args.out / "sim"), "--servo", "priv", "--slop", "--n-random", str(ROBOTS),
                "--repeats", "0", *LABEL, "--seed", str(args.seed), *isaac]
    CR = load_module(CHECK_RISE, "check_rise")
    torch, dev = CR.torch, CR.dev
    config = CR.net_config()
    settings = {"rounds": args.rounds, "seed": args.seed, "lr": LR, "batch": BATCH, "steps_per_round": STEPS,
                "keep": KEEP, "buffer_rows": BUFFER_ROWS, "held_out": HELD_OUT}
    torch.manual_seed(args.seed)
    gen = torch.Generator().manual_seed(args.seed)
    if args.start is None:
        net, learn_from = CR.SN.StandNet().to(dev).eval(), 1
    else:
        net, _ = CR.SN.load(args.start, config, dev, knee_bands_before_12_27=True, hip_play_before_12_28=True)
        CR.SN.switch_off(net, CR.CONTRACT)
        learn_from = args.first_round + COLLECT_ROUNDS
        settings.update({"start": args.start.name, "start_sha256": hashlib.sha256(args.start.read_bytes()).hexdigest(),
                         "first_round": args.first_round, "learn_from": learn_from,
                         "switched_off": list(CR.SN.SWITCHED_OFF)})
    opt = torch.optim.Adam(net.parameters(), lr=LR)
    buf = Buffer(torch, CR.SN.N_OBS, args.seed)
    alone = args.rounds / 3.0                                   # the network drives every robot from this round on
    scores, stop = [], None
    log = open(args.out / "train_log.jsonl", "w")
    for r in range(args.first_round, args.rounds + 1):
        t0 = time.time()
        share = max(0.0, 1.0 - (r - 1) / max(alone - 1.0, 1e-9))
        held_rows, line = play_round(CR, net, r, args.seed + r, share, gen, buf)
        if r == 1:
            standardise(net, CR.SN.readings(CR.CONTRACT)[1], buf.obs[:buf.n])
        t1 = time.time()
        if not line["nan"]:
            line["train_loss"] = (learn(torch, net, opt, buf, STEPS, (r - 1) * STEPS, args.rounds * STEPS, dev)
                                  if r >= learn_from else {})
            line["held_out_loss"] = held_out_loss(torch, net, held_rows, dev)
            line["nan"] = not (all(math.isfinite(x) for x in line["train_loss"].values() if x is not None)
                               and all(bool(torch.isfinite(p).all()) for p in net.parameters()))
        line.update({"buffer_rows": buf.n, "learn_s": time.time() - t1, "round_s": time.time() - t0})
        if line["nan"]:
            stop = "a NaN: the loss, the weights, the network's output or the simulation"
        CR.SN.save(args.out / f"model_{'nan' if stop else 'last'}.pt", net, config, round=r, args=settings)
        if r % args.score_every == 0 and not stop:
            ckpt = args.out / f"model_{r}.pt"
            CR.SN.save(ckpt, net, config, round=r, args=settings)
            torch.cuda.empty_cache()
            try:
                line["score"] = score(CR.GATES, ckpt, args.out / f"score_{r}")
                scores.append((r, line["score"]["beats_reference"]))
            except (OSError, ValueError, subprocess.TimeoutExpired) as exc:     # the checkpoint can be scored by hand
                line["score"] = {"failed": repr(exc)}
            if falling_back(scores, alone):
                stop = "two scores in a row don't beat the position-holding controller, after one that did"
        line.update({"total_s": time.time() - t0, "main_memory_gb": main_memory_gb(), "stop": stop})
        log.write(json.dumps(line) + "\n")
        log.flush()
        print("[TRAIN]", json.dumps(line), flush=True)
        if stop:
            break
    print("[TRAIN] done", stop or "", flush=True)
    CR.env.close()
    CR.app.close()


if __name__ == "__main__":
    main()
