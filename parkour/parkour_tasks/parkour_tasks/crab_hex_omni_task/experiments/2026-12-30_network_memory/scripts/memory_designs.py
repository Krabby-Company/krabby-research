"""The memory designs of the 2026-12-30 screen, and the one loop that fits them. Both tests import this file.

A design is the same modules, sizes and update rates for the stand and for the walker; only the widths of the readings
and the weights differ. Every design is

    now (0.2 s of body readings at 50 Hz + the camera's current code) ----+
    memory parts, all fed by one 10 Hz stream (body readings + camera) ---+--> 512 / 256 / 128 --> outputs

The parts: ``short`` the last 1 s of the stream; ``snaps`` 50 entries 0.8 s apart (the stand's memory today); ``gru`` one
update per entry; ``slow`` one update per 0.8 s; ``attn`` attention over the last 10 s and the pins; ``delta`` linear
attention (DeltaNet); ``latch`` the pins alone. The PINS are copies of four stream entries: three events (the stand: the
start of the rise, lift-off, the end of the rise) and the last entry with a valid camera reading.

``self_test`` checks on made-up data, where the answer is known, that each design can and can't do what it should.
"""
from __future__ import annotations

import math
import time

import torch
import torch.nn as nn

HZ, PINS, OUT = 10, 4, 128
#: name -> (parts, the entries a gradient runs back through). In order of simplicity, which settles "the simplest".
DESIGNS = {
    "short": (("short",), 0),
    "short_latch": (("short", "latch"), 0),
    "stand_today": (("short", "snaps"), 0),               # today's stand memory, with 1 s of camera
    "walker_today": (("gru",), 24),                       # today's walker: trained through 2.4 s
    "gru": (("gru",), 64),
    "gru_latch": (("gru", "latch"), 64),
    "slow_gru": (("short", "slow"), 600),
    "delta_latch": (("delta", "latch"), 64),
    "attn_pins": (("attn",), 0),
}


class Data:
    """``body`` (N, T, b) and ``cam`` (C, N, T, c), the 10 Hz stream, ``c``'s last two columns the camera's valid flag and
    the reading's age; ``length`` (N,) entries that exist; ``pins`` (N, 3) the entry each event pin is written at (-1
    never), or (N, T, 3) the entry each one holds at every entry, for events that come again; questions: ``q_n``, ``q_t`` (M,) robot and entry, ``now`` (M, d), ``extra`` (M, e), ``y`` (M, k), ``w`` (k,)
    the loss weights. C is the camera cases; a fit draws one per robot (or per question) at random."""

    def __init__(self, body, cam, length, pins, q_n, q_t, now, extra, y, w, dev="cuda"):
        to = lambda x, d: x.to(dev, d)
        self.dev, self.N, self.T, self.C = dev, body.shape[0], body.shape[1], cam.shape[0]
        self.body, self.cam, self.length = to(body, torch.float16), to(cam, torch.float16), to(length, torch.long)
        self.pins, self.q_n, self.q_t = to(pins, torch.long), to(q_n, torch.long), to(q_t, torch.long)
        self.now, self.extra, self.y, self.w = (to(v, v.dtype) for v in (now, extra, y, w))
        valid = self.cam[..., -2] > 0.5
        step = torch.arange(self.T, device=dev).expand(self.C, self.N, self.T)
        self.last_good = torch.where(valid, step, torch.full_like(step, -1)).cummax(-1).values.to(torch.int32)
        order = torch.argsort(self.q_n * self.T + self.q_t)
        for k in ("q_n", "q_t", "now", "extra", "y"):
            setattr(self, k, getattr(self, k)[order])
        count = torch.bincount(self.q_n, minlength=self.N)
        self.q_end = count.cumsum(0)
        self.q_start = self.q_end - count

    def set_norm(self, robots):
        """Scales from the training robots only. The camera's flag and age keep their own scale."""
        b = self.body[robots][:, ::7].float().reshape(-1, self.body.shape[-1])
        c = self.cam[:, robots][:, :, ::7].float().reshape(-1, self.cam.shape[-1])
        q = torch.isin(self.q_n, robots)
        self.norm = [(v.mean(0), v.std(0, unbiased=False) + 1e-3) for v in (b, c, self.now[q].float(), self.extra[q].float())]
        self.norm[1][0][-2:], self.norm[1][1][-2:] = 0.0, 1.0

    def entries(self, c, n, t):
        """Stream entries (..., b + c), zero before the start."""
        (bm, bs), (cm, cs) = self.norm[:2]
        ok = (t >= 0)[..., None]
        t = t.clamp_min(0)
        x = torch.cat([((self.body[n, t].float() - bm) / bs), ((self.cam[c, n, t].float() - cm) / cs)], -1)
        return x.clamp(-6, 6) * ok

    def pin_steps(self, c, n, t):
        ev = self.pins[n] if self.pins.dim() == 2 else self.pins[n, t]
        ev = torch.where((ev >= 0) & (ev <= t[..., None]), ev, torch.full_like(ev, -1))
        return torch.cat([ev, self.last_good[c, n, t].long()[..., None]], -1)

    def question(self, i, c):
        (nm, ns), (em, es) = self.norm[2:]
        n, t = self.q_n[i], self.q_t[i]
        cm, cs = self.norm[1]
        return torch.cat([((self.now[i].float() - nm) / ns).clamp(-6, 6), ((self.cam[c, n, t].float() - cm) / cs).clamp(-6, 6),
                          ((self.extra[i].float() - em) / es).clamp(-6, 6)], -1)


def age_code(age_s):
    """(...,) seconds -> (..., 8): log age, and whether there is an entry."""
    a = torch.log1p(age_s.clamp_min(0).float())
    return torch.stack([a, a**2 / 5, torch.exp(-age_s / 0.3), torch.exp(-age_s), torch.exp(-age_s / 3), torch.exp(-age_s / 10),
                        torch.exp(-age_s / 40), torch.ones_like(a)], -1)


class DeltaLayer(nn.Module):
    """A DeltaNet layer: a small table per head that each entry corrects, W <- W + b (v - W k) k^T, read with q."""

    def __init__(self, d, heads=4):
        super().__init__()
        self.h, self.m = heads, d // heads
        self.norm, self.qkv, self.beta, self.out = nn.LayerNorm(d), nn.Linear(d, 3 * d), nn.Linear(d, heads), nn.Linear(d, d)
        self.ff = nn.Sequential(nn.LayerNorm(d), nn.Linear(d, 2 * d), nn.ELU(), nn.Linear(2 * d, d))

    def forward(self, x, W):
        B, T, d = x.shape
        q, k, v = self.qkv(self.norm(x)).view(B, T, self.h, 3 * self.m).split(self.m, -1)
        k, q = nn.functional.normalize(k, dim=-1), nn.functional.normalize(q, dim=-1)
        k, q, v = (a.transpose(1, 2) for a in (k, q, v))                            # (B, heads, T, m)
        b = torch.sigmoid(self.beta(x)).transpose(1, 2)[..., None]
        # each entry's correction u_t = b_t (v_t - W_t-1 k_t) needs the ones before it: one unit-triangular solve does all T
        near = torch.tril(k @ k.transpose(-1, -2), -1)
        u = torch.linalg.solve_triangular(torch.eye(T, device=x.device) + b * near, b * (v - k @ W.transpose(-1, -2)), upper=False,
                                          unitriangular=True)
        read = q @ W.transpose(-1, -2) + torch.tril(q @ k.transpose(-1, -2)) @ u
        W = W + u.transpose(-1, -2) @ k
        x = x + self.out(read.transpose(1, 2).reshape(B, T, d))
        return x + self.ff(x), W


class Design(nn.Module):
    def __init__(self, name, d_entry, d_question, n_out):
        super().__init__()
        self.name, (self.parts, self.back) = name, DESIGNS[name]
        self.recurrent = next((p for p in self.parts if p in ("gru", "slow", "delta")), None)
        width = d_question
        if self.recurrent or "attn" in self.parts:
            self.embed = nn.Sequential(nn.Linear(d_entry, 128), nn.ELU(), nn.Linear(128, 128))
            self.read = nn.Sequential(nn.Linear({"gru": 512, "slow": 128}.get(self.recurrent, 128), OUT), nn.Tanh())
            width += OUT
        if self.recurrent == "gru":
            self.cell = nn.GRU(128, 512, batch_first=True)
        if self.recurrent == "slow":
            self.cell = nn.GRU(128, 128, batch_first=True)
        if self.recurrent == "delta":
            self.cell = nn.ModuleList([DeltaLayer(128), DeltaLayer(128)])
        if "attn" in self.parts:
            self.age, self.ask = nn.Linear(8, 128), nn.Linear(d_question, 128)
            self.kind = nn.Parameter(torch.zeros(PINS + 1, 128))
            self.cell = nn.TransformerEncoder(nn.TransformerEncoderLayer(128, 4, 256, 0.0, "gelu", batch_first=True, norm_first=True), 2,
                                              enable_nested_tensor=False)
            self.gate = nn.Parameter(torch.zeros(OUT))
        width += {True: 10 * d_entry}.get("short" in self.parts, 0) + {True: 50 * d_entry}.get("snaps" in self.parts, 0)
        width += {True: PINS * (d_entry + 8)}.get("latch" in self.parts, 0)
        self.head = nn.Sequential(nn.Linear(width, 512), nn.ELU(), nn.Linear(512, 256), nn.ELU(), nn.Linear(256, 128), nn.ELU(),
                                  nn.Linear(128, n_out))

    def start(self, n, dev):
        if self.recurrent == "delta":
            return torch.zeros(2, n, 4, 32, 32, device=dev)
        return torch.zeros(1, n, self.cell.hidden_size, device=dev)

    def roll(self, x, state):
        """The recurrent part over ``x`` (B, T, e): its output after each entry, and the state."""
        if self.recurrent == "slow":                       # T is whole 0.8 s blocks; an output holds until the next block is full
            B, T, e = x.shape
            h, state2 = self.cell(self.embed(x.view(B, T // 8, 8, e).mean(2)), state)
            held = torch.cat([state[0][:, None], h], 1).repeat_interleave(8, 1)
            return held[:, 1:T + 1], state2
        z = self.embed(x)
        if self.recurrent == "gru":
            return self.cell(z, state)
        W = []
        for layer, w in zip(self.cell, state):
            z, w = layer(z, w)
            W.append(w)
        return z, torch.stack(W)

    def answer(self, data, i, c, memory=None):
        """The outputs for questions ``i`` in camera cases ``c``; ``memory`` is the recurrent part's output at each."""
        n, t = data.q_n[i], data.q_t[i]
        q = data.question(i, c)
        x = [q]
        window = lambda lags: data.entries(c[:, None], n[:, None], t[:, None] - torch.as_tensor(lags, device=t.device)[None])
        pins = lambda: (lambda s: (data.entries(c[:, None], n[:, None], s), age_code((t[:, None] - s).float() / HZ) * (s >= 0)[..., None],
                                   s >= 0))(data.pin_steps(c, n, t))
        if "short" in self.parts:
            x.append(window(range(10)).flatten(1))
        if "snaps" in self.parts:
            x.append(window(range(8, 401, 8)).flatten(1))
        if self.recurrent:
            x.append(self.read(memory))
        if "latch" in self.parts:
            e, a, _ = pins()
            x.append(torch.cat([e, a], -1).flatten(1))
        if "attn" in self.parts:
            lags = torch.arange(100, device=t.device)
            e, (p, pa, pok) = window(lags), pins()
            keys = torch.cat([self.embed(torch.cat([e, p], 1)) + self.age(torch.cat([age_code(lags.float() / HZ).expand(len(t), -1, -1), pa], 1))
                              + torch.cat([self.kind[:1].expand(100, -1), self.kind[1:]])[None], self.ask(q)[:, None]], 1)
            none = torch.cat([t[:, None] < lags[None], ~pok, torch.zeros_like(pok[:, :1])], 1)
            with torch.autocast("cuda", torch.bfloat16):                 # half the time and memory
                seen = self.cell(keys, src_key_padding_mask=none)[:, -1]
            x.append(torch.sigmoid(self.gate + 1) * self.read(seen.float()))
        x = torch.cat(x, 1)
        return self.head(x + 0.03 * torch.randn_like(x) if self.training else x)


def predict(net, data, robots, case):
    """``(questions, outputs)`` for every question of ``robots`` in camera case ``case``."""
    net.eval()
    with torch.no_grad():
        idx = torch.isin(data.q_n, robots).nonzero().squeeze(1)
        if not net.recurrent:
            return idx, torch.cat([net.answer(data, i, torch.full_like(i, case)) for i in idx.split(4096)])
        out = torch.zeros(len(idx), data.y.shape[1], device=data.dev)
        where = torch.full((len(data.q_n),), -1, device=data.dev)
        where[idx] = torch.arange(len(idx), device=data.dev)
        win = 600 if net.recurrent == "slow" else 200
        for rb in robots.split(512):
            state = net.start(len(rb), data.dev)
            for a in range(0, data.T, win):
                steps = torch.arange(a, a + win, device=data.dev)
                x = data.entries(torch.full_like(rb, case)[:, None], rb[:, None], torch.where(steps < data.T, steps, -1)[None].expand(len(rb), -1))
                m, state = net.roll(x, state)
                i, row = in_window(data, rb, torch.full_like(rb, a), win)
                if len(i):
                    out[where[i]] = net.answer(data, i, torch.full_like(i, case), m[row, data.q_t[i] - a])
        return idx, out


def in_window(data, robots, start, win):
    """The questions of ``robots[r]`` inside ``[start[r], start[r] + win)``, and each one's row ``r``."""
    count = data.q_end[robots] - data.q_start[robots]
    row = torch.repeat_interleave(torch.arange(len(robots), device=data.dev), count)
    first = torch.repeat_interleave(count.cumsum(0) - count, count)
    i = data.q_start[robots][row] + torch.arange(len(row), device=data.dev) - first
    ok = (data.q_t[i] >= start[row]) & (data.q_t[i] < start[row] + win)
    return i[ok], row[ok]


def loss_of(p, y, w):
    ok = torch.isfinite(y)
    return (((p - torch.where(ok, y, p)) ** 2) * w).sum(0).div(ok.sum(0).clamp_min(1)).sum()


def fit(name, data, train, val, lr, seed, steps=2500, questions=6000, every=100, cases=None, log=None):
    """Fit one design. Every design gets the same number of steps, about the same questions a step, the same schedule and
    the same stopping rule (the best validation loss, over its camera ``cases``, by default all). ``train``, ``val``: robot
    numbers."""
    torch.manual_seed(seed)
    cases = torch.arange(data.C, device=data.dev) if cases is None else torch.tensor(cases, device=data.dev)
    t0, dev = time.time(), data.dev
    d_entry = data.body.shape[-1] + data.cam.shape[-1]
    net = Design(name, d_entry, data.now.shape[1] + data.cam.shape[-1] + data.extra.shape[1], data.y.shape[1]).to(dev)
    opt = torch.optim.AdamW(net.parameters(), lr, weight_decay=0.01)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, steps)
    pool = torch.isin(data.q_n, train).nonzero().squeeze(1)
    best = (math.inf, None, 0)
    if net.recurrent:
        win = net.back
        per = len(pool) / float(data.length[train].sum())                         # questions per entry
        slots = int(min(1024 * 64 // min(win, 64), max(512, round(questions / (per * win)))))   # the cap is GPU memory
        life = torch.div(data.length + win - 1, win, rounding_mode="floor")
        robot = train[torch.randint(len(train), (slots,), device=dev)]
        # staggered, so a step sees every phase of a run; a slot starts with a fresh state and an entry-0 start
        at = -torch.randint(0, int(life[train].max()), (slots,), device=dev)
        case, state = cases[torch.randint(len(cases), (slots,), device=dev)], net.start(slots, dev)
        for _ in range(int(life[train].max())):                                  # fill the pipeline without learning
            with torch.no_grad():
                state, at, robot, case, _ = advance(net, data, train, life, state, at, robot, case, win, cases)
    for k in range(steps):
        net.train()
        if net.recurrent:
            state, at, robot, case, (i, c, m) = advance(net, data, train, life, state, at, robot, case, win, cases)
            if len(i) > questions:                                               # long windows: many robots, the same number of questions
                s = torch.randperm(len(i), device=dev)[:questions]
                i, c, m = i[s], c[s], m[s]
            if not len(i):
                continue
            p = net.answer(data, i, c, m)
        else:
            i = pool[torch.randint(len(pool), (questions,), device=dev)]
            p = net.answer(data, i, cases[torch.randint(len(cases), (len(i),), device=dev)])
        loss = loss_of(p, data.y[i], data.w)
        opt.zero_grad()
        loss.backward()
        nn.utils.clip_grad_norm_(net.parameters(), 1.0)
        opt.step()
        sched.step()
        if (k + 1) % every == 0 or k + 1 == steps:
            v = sum(float(loss_of(o, data.y[i], data.w)) for i, o in (predict(net, data, val, int(c)) for c in cases)) / len(cases)
            if v < best[0]:
                best = (v, {a: b.detach().clone() for a, b in net.state_dict().items()}, k + 1)
            if log:
                log(f"{name} lr {lr:g} seed {seed} step {k + 1} train {float(loss):.4f} val {v:.4f}")
    net.load_state_dict(best[1])
    return net, {"design": name, "lr": lr, "seed": seed, "val": best[0], "best_step": best[2], "s": round(time.time() - t0),
                 "parameters": sum(p.numel() for p in net.parameters()),
                 "gpu_gb": round(torch.cuda.max_memory_allocated() / 1e9, 1)}


def advance(net, data, train, life, state, at, robot, case, win, cases):
    """One window for every slot. A slot whose run is over takes a new robot, a new camera case and a fresh state."""
    done = at >= life[robot]
    n = int(done.sum())
    if n:
        robot, case, at = robot.clone(), case.clone(), torch.where(done, torch.zeros_like(at), at)
        robot[done] = train[torch.randint(len(train), (n,), device=data.dev)]
        case[done] = cases[torch.randint(len(cases), (n,), device=data.dev)]
    fresh = (at <= 0).view(1, -1, *[1] * (state.dim() - 2))
    state = torch.where(fresh, torch.zeros_like(state), state.detach())
    start = at * win
    steps = start[:, None] + torch.arange(win, device=data.dev)[None]
    ok = (steps >= 0) & (steps < data.length[robot][:, None])
    x = data.entries(case[:, None], robot[:, None], torch.where(ok, steps, torch.full_like(steps, -1)))
    m, state = net.roll(x, state)
    i, row = in_window(data, robot, start, win)
    keep = at[row] >= 0
    i, row = i[keep], row[keep]
    return state, at + 1, robot, case, (i, case[row], m[row, data.q_t[i] - start[row]])


def self_test(names, steps=600):
    """Made-up robots with three hidden numbers: A is shown once, at lift-off; B is redrawn and shown every 10 s; C is on
    the camera until it fails. A design should recover exactly the ones its memory reaches."""
    x = torch.randn(1, 40, 128, device="cuda")
    layer, W = DeltaLayer(128).cuda(), torch.randn(1, 4, 32, 32, device="cuda")
    whole, end = layer(x, W)
    a, mid = layer(x[:, :17], W)
    b, end2 = layer(x[:, 17:], mid)
    assert torch.allclose(whole, torch.cat([a, b], 1), atol=1e-4) and torch.allclose(end, end2, atol=1e-4), "DeltaNet: split run differs"
    g = torch.Generator().manual_seed(0)
    N, T = 2000, 800
    body, a, c = torch.randn(N, T, 6, generator=g) * 0.3, torch.randn(N, generator=g), torch.randn(N, 1, 1, generator=g)
    lift, r = torch.randint(60, 120, (N,), generator=g), torch.arange(N)
    body[..., 3:] = 0
    body[r, lift, 0], body[r, lift, 3] = a, 1.0
    block = torch.arange(2, 8) * 100
    b = torch.randn(N, 6, generator=g)
    body[r[:, None], block, 1], body[r[:, None], block, 4] = b, 1.0
    q_t = block[None, :, None] + torch.randint(40, 61, (N, 6, 10), generator=g)
    y = torch.stack([a[:, None, None].expand(N, 6, 10), b[..., None].expand(N, 6, 10), c.expand(N, 6, 10)], -1).reshape(-1, 3)
    cam = torch.stack([torch.cat([c.expand(N, T, 1), torch.ones(N, T, 1), torch.zeros(N, T, 1)], -1)] * 2)
    cam[1][torch.arange(T)[None] >= torch.randint(130, 200, (N,), generator=g)[:, None]] = 0.0
    q_n = r[:, None, None].expand(N, 6, 10).reshape(-1)
    d = Data(body, cam, torch.full((N,), T), torch.stack([lift - 40, lift, lift + 60], 1), q_n, q_t.reshape(-1),
             torch.randn(len(q_n), 5, generator=g), torch.zeros(len(q_n), 0), y, torch.ones(3))
    tr, va, te = torch.arange(0, 1400, device="cuda"), torch.arange(1400, 1600, device="cuda"), torch.arange(1600, N, device="cuda")
    d.set_norm(tr)
    for name in names:
        torch.cuda.reset_peak_memory_stats()
        net, info = fit(name, d, tr, va, 1e-3, 0, steps=steps)
        r2 = []
        for case in (0, 1):
            i, p = predict(net, d, te, case)
            late = d.q_t[i] >= 640                                                   # 52 s or more after lift-off
            r2.append(1 - ((p - d.y[i]) ** 2)[late].mean(0) / d.y[i][late].var(0))
        print(f"{name:13s} lift-off, 52 s ago {r2[0][0]:5.2f} | 4-6 s ago {r2[0][1]:5.2f} | camera on {r2[0][2]:5.2f} | camera lost 44 s ago "
              f"{r2[1][2]:5.2f} | {info['s']} s, {info['parameters'] / 1e6:.2f} M, {info['gpu_gb']} GB", flush=True)


if __name__ == "__main__":
    import sys

    self_test(sys.argv[1:] or DESIGNS)
