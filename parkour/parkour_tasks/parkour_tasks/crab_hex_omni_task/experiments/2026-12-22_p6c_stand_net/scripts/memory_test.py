"""The memory test of 2026-12-22: which memory tells a network what the stand needs, with and without a height sensor.

The same small network on the same recordings (``memory_probe.py``'s); only the input's memory changes. It predicts each
rod's correction to the posture that would put the body at the commanded height, and the body's height error. It trains
on robots the scores never see. The memory carries rods, currents, tilt, the commanded height and (if any) the height
reading. Past duties are left out everywhere, or the network could score well by copying the driver.

  memory_test.py --recordings DIR --steps 2500 --seeds 0,1,2 --shapes 0,1,2,3,4,5,6 --out memory_test.json
  memory_test.py --recordings DIR --steps 2500 --seeds 0,1,2 --shapes 7,8,9 --depth none,10 --out memory_test_40s.json

``DIR/<run>/rec.pt``: one recording each. The robots are split by their order: the last ``--ntest`` for the scores, the
``--ntest`` before them to choose the stopping step, the rest to train on.
"""
import argparse
import glob
import json
import time

import torch

ap = argparse.ArgumentParser()
ap.add_argument('--recordings', required=True)
ap.add_argument('--steps', type=int, default=6000)
ap.add_argument('--seeds', default='0')
ap.add_argument('--out', required=True)
ap.add_argument('--depth', default='none,10,3')
ap.add_argument('--shapes', default='all')
ap.add_argument('--files', default='*')
ap.add_argument('--ntest', type=int, default=480)
a = ap.parse_args()
dev = 'cuda'
fs = sorted(glob.glob(a.recordings + '/' + a.files + '/rec.pt'))
P = [torch.load(f, map_location='cpu') for f in fs]
T = max((p['frame'].shape[0] for p in P))
dt = P[0]['dt']
print(len(fs), 'files', T, 'ticks dt', dt)


def pad(x):
    return torch.cat([x, x[-1:].expand(T - x.shape[0], *x.shape[1:])]) if x.shape[0] < T else x


def cat(k):
    return torch.cat([pad(p[k]) for p in P], 1)


F = torch.nan_to_num(cat('frame').float())
act = cat('active').clone()
for i, p in enumerate(P):
    act[p['frame'].shape[0]:, sum((q['frame'].shape[1] for q in P[:i])):
        sum((q['frame'].shape[1] for q in P[:i + 1]))] = False
# the frame without its duties
keep = [i for i in range(100) if not (12 <= i < 18 or 48 <= i < 54 or 84 <= i < 90)]
# the memory's readings: hip_rod, knee_rod, hip_current, knee_current, the two IMUs' roll and pitch
hx = list(range(0, 6)) + list(range(36, 42)) + list(range(18, 24)) + list(range(54, 60)) + [93, 94, 98, 99]
lab = (cat('label').float().clamp(-25, 25) / 5).to(dev)
ht = cat('h_true').to(dev)
hl = cat('h_lim').to(dev)
lifted = cat('lifted').to(dev)
act = act.to(dev)
tr = torch.cat([p['t_ramp'] for p in P]).to(dev)
lt = torch.cat([p['lift_t'] for p in P]).to(dev)
N = ht.shape[1]
F = F.to(dev)
cur = F[..., keep]
g = torch.Generator(device=dev)
g.manual_seed(5)
sd = cur.reshape(-1, cur.shape[-1])[::97]
cm, cs = (sd.mean(0), sd.std(0) + 0.001)
cur = ((cur - cm) / cs).clamp(-6, 6).half()
hf = F[..., hx]
s2 = hf.reshape(-1, hf.shape[-1])[::97]
hf = ((hf - s2.mean(0)) / (s2.std(0) + 0.001)).clamp(-6, 6)
del F
h0 = hl[0]
cmd = (hl - 0.63) / 0.04


def depth(kind):
    """No sensor, or the true height with a fixed offset per robot (12 and 5 mm sd), ``kind`` mm of noise, 60 ms old."""
    if kind == 'none':
        return torch.zeros_like(ht)
    s = float(kind) / 1000
    off = torch.randn(N, generator=g, device=dev) * 0.012 + torch.randn(N, generator=g, device=dev) * 0.005
    n = torch.randn(T // 2 + 2, N, generator=g, device=dev) * s
    n = n.repeat_interleave(2, 0)[:T]  # a fresh sample every other tick (25 Hz)
    d = torch.cat([ht[:1].expand(3, N), ht[:-3]]) + off + n
    return (d - 0.63) / 0.04


SH = {'now only': [], '0.2 s, every tick': list(range(1, 11)), '1 s, every tick': list(range(1, 51)),
      '5 s, 10 a second': [5 * i for i in range(1, 51)], '25 s, 2 a second': [25 * i for i in range(1, 51)],
      '0.2 s every tick + 25 s, 2 a second': list(range(1, 11)) + [25 * i for i in range(1, 51)],
      '0.2 s every tick + 5 s, 10 a second': list(range(1, 11)) + [5 * i for i in range(1, 51)]}
SH.update({'40 s, 1.25 a second': [40 * i for i in range(1, 51)],
           '0.2 s every tick + 40 s, 1.25 a second': list(range(1, 11)) + [40 * i for i in range(1, 51)],
           '0.2 s every tick + 10 s, 5 a second': list(range(1, 11)) + [10 * i for i in range(1, 51)]})
if a.shapes != 'all':
    SH = {k: v for i, (k, v) in enumerate(SH.items()) if str(i) in a.shapes.split(',')}
ntest = a.ntest
te = torch.arange(N - ntest, N, device=dev)
trn = torch.arange(0, N - ntest, device=dev)
idx = act.nonzero()
itr = idx[idx[:, 1] < N - 2 * ntest]
iva = idx[(idx[:, 1] >= N - 2 * ntest) & (idx[:, 1] < N - ntest)]
iva = iva[torch.randperm(len(iva), generator=g, device=dev)[:60000]]
ite = idx[idx[:, 1] >= N - ntest]
y_h = (ht - hl) / 0.0254
print('robots', N, 'train rows', len(itr), 'test rows', len(ite),
      'height error sd now, in', float(y_h[act & lifted].std()))


def build(H, D, b, lags):
    t, n = (b[:, 0], b[:, 1])
    x = [cur[t, n].float(), cmd[t, n][:, None], D[t, n][:, None]]
    if lags:
        tt = (t[:, None] - torch.tensor(lags, device=dev)[None]).clamp_min(0)
        x.append(H[tt, n[:, None]].reshape(len(t), -1).float())
    return torch.cat(x, 1)


res = []
for dk in a.depth.split(','):
    D = depth(dk)
    H = torch.cat([hf, cmd[..., None], D[..., None]], -1).half()
    for name, lags in SH.items():
        for sd_ in map(int, a.seeds.split(',')):
            torch.manual_seed(sd_)
            t0 = time.time()
            dim = build(H, D, itr[:2], lags).shape[1]
            net = torch.nn.Sequential(torch.nn.Linear(dim, 512), torch.nn.ELU(), torch.nn.Linear(512, 256),
                                      torch.nn.ELU(), torch.nn.Linear(256, 128), torch.nn.ELU(),
                                      torch.nn.Linear(128, 13)).to(dev)
            op = torch.optim.AdamW(net.parameters(), 0.0005, weight_decay=0.01)
            sc = torch.optim.lr_scheduler.CosineAnnealingLR(op, a.steps)
            for k in range(a.steps):
                b = itr[torch.randint(0, len(itr), (8192,), device=dev)]
                x = build(H, D, b, lags)
                x = x + 0.03 * torch.randn_like(x)
                p = net(x)
                l = ((p[:, :12] - lab[b[:, 0], b[:, 1]]) ** 2).mean() + \
                    0.05 * ((p[:, 12] - y_h[b[:, 0], b[:, 1]]) ** 2).mean()
                op.zero_grad()
                l.backward()
                op.step()
                sc.step()
                if (k + 1) % 100 == 0:
                    with torch.no_grad():
                        q = net(build(H, D, iva, lags))
                        v = float(((q[:, :12] - lab[iva[:, 0], iva[:, 1]]) ** 2).mean() +
                                  0.05 * ((q[:, 12] - y_h[iva[:, 0], iva[:, 1]]) ** 2).mean())
                    if k < 100 or v < best[0]:
                        best = (v, k + 1, {n_: t_.clone() for n_, t_ in net.state_dict().items()})
            net.load_state_dict(best[2])
            with torch.no_grad():
                E = []
                HE = torch.full((T, N), float('nan'), device=dev)
                for i in range(0, len(ite), 65536):
                    b = ite[i:i + 65536]
                    p = net(build(H, D, b, lags))
                    E.append(25 * ((p[:, :12] - lab[b[:, 0], b[:, 1]]) ** 2).mean(1))
                    HE[b[:, 0], b[:, 1]] = p[:, 12] - y_h[b[:, 0], b[:, 1]]
                E = torch.cat(E)
                tt = ite[:, 0] * dt
                r = tr[ite[:, 1]]
                L = lifted[ite[:, 0], ite[:, 1]]
                ph = {'before lift-off': ~L, 'rising': L & (tt < r), 'hold': tt >= r}
                d = {k: float(E[m].mean().sqrt()) for k, m in ph.items()}
                tab = torch.arange(T, device=dev)[:, None] * dt

                def share(lo, hi):
                    m = (tab >= tr + lo) & (tab < tr + hi) & act
                    x = torch.where(m, HE, torch.nan)
                    e = torch.nanmean(x, 0)[te]
                    e = e[torch.isfinite(e) & torch.isfinite(lt[te])]
                    return (float((e.abs() <= 1).float().mean()), float(e.std()))
                a1, s1 = share(0, 2)
                a2, s2 = share(12, 15)
            o = {'depth': dk, 'memory': name, 'seed': sd_, 'dim': dim, 'rod_rmse_mm': {**d, 'all': float(E.mean().sqrt())},
                 'height_top': [a1, s1], 'height_hold_end': [a2, s2], 'best_step': best[1], 'val': best[0],
                 's': round(time.time() - t0)}
            res.append(o)
            print('depth %-4s | %-38s | rod error mm: all %.2f before %.2f rising %.2f hold %.2f | knows height within '
                  '1 in: top %.0f%% (sd %.2f in), hold end %.0f%% (sd %.2f) | step %d %ds' % (
                      dk, name, o['rod_rmse_mm']['all'], d['before lift-off'], d['rising'], d['hold'], 100 * a1, s1,
                      100 * a2, s2, best[1], o['s']), flush=True)
            json.dump(res, open(a.out, 'w'), indent=1)
