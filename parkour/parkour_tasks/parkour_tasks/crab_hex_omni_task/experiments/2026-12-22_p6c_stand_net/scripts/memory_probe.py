"""The memory test's recorder (2026-12-22): writes a copy of ``check_rise.py`` that records what the robot reads.

The teacher drives, but holds the true height at the commanded one plus a slow random error, so that a network can't
read the height off the command. The label is each rod's correction to the posture that would put the body at the
commanded height. 15 s hold, no duty-0 phase. Each tick's stand observation, label and true height go to ``rec.pt``.

It edits ``check_rise.py`` **as it was at 59687645**, before P6c PR 1 made it a loop, so run it in a checkout of that
commit: ``memory_probe.py CHECK_RISE_DIR OUT.py``, then, for the four recordings of 12-22 (seeds 9001-9004),
``python OUT.py --out DIR/b9001 --servo priv --slop --repeats 0 --n-random 960 --seed 9001 --headless``.
"""
import sys

SC, OUT = sys.argv[1].rstrip("/") + "/", sys.argv[2]
s = open(SC + 'check_rise.py').read()


def r(a, b):
    global s
    assert s.count(a) == 1, (s.count(a), a)
    s = s.replace(a, b)


r('HERE = Path(__file__).resolve().parent',f'HERE = Path("{SC[:-1]}")   # PROBE copy: the originals beside it are read, never written')
r('RATE_M_S, T_END_S, SETTLE_S, DUTY0_S = 0.005, 5.0, 0.8, 3.0','RATE_M_S, T_END_S, SETTLE_S, DUTY0_S = 0.005, 15.0, 0.8, 0.0')
r('nan_seen = False\nfor kt in range','''nan_seen = False
# PROBE 2: the driver is the teacher holding the TRUE height at h_lim + b(t), b a slow random error (OU, sd 38 mm, 10 s, clamped at
# 75 mm), plus 4 mm / 1 s per leg; the label is each rod's correction (mm) to the posture that would put the body at h_lim. Recorded at 50 Hz: the contract's frame, the limits, h_lim, the true height, the label.
_pg = torch.Generator(device=dev); _pg.manual_seed(args.seed + 991)
def _ou(x, sd, tau):
    a = math.exp(-dt / tau)
    return a * x + sd * math.sqrt(1 - a * a) * torch.randn(x.shape, generator=_pg, device=dev, dtype=x.dtype)
_pc = 0.038 * torch.randn((N, 1), generator=_pg, device=dev, dtype=torch.float64); _pl = torch.zeros((N, 6), device=dev, dtype=torch.float64)
REC = {k: [] for k in ("frame", "label", "h_true", "h_lim", "active", "bits", "lifted")}; REC_LIM = None
for kt in range''')
r('''        dh_raw, dk_raw = out["hip"]["duty"], out["knee"]["duty"]
    elif args.rowset == "sweep":''','''        dh_raw, dk_raw = out["hip"]["duty"], out["knee"]["duty"]
        _hh = teacher.heights(h_lim, t) - (h_true - h_lim)[:, None]
        _o = servo.duty(_hh, _hh, term._hip_rod_len, term._knee_rod_len, f_h, f_k, duty.laws["hip"].p, duty.laws["knee"].p, cap_h, cap_k,
                        hip_pins=pins, mount=mount)
        _lab = 1000.0 * torch.cat([_o["rod_h_tgt"] - term._hip_rod_len, _o["rod_k_tgt"] - term._knee_rod_len], 1)
        _ob = contract.observe(torch.cat([h_lim[:, None].double(), torch.zeros((N, 12), device=dev, dtype=torch.float64)], 1), kind="stand")
        if REC_LIM is None: REC_LIM = _ob[:, 100:172].float().cpu()
        for _k, _v in (("frame", _ob[:, :100].half()), ("label", _lab.half()), ("h_true", h_true.float()), ("h_lim", h_lim.float()),
                       ("active", active.clone()), ("bits", bits.to(torch.uint8)), ("lifted", torch.isfinite(lift_t))):
            REC[_k].append(_v.cpu())
        _p0 = _pl.to(h_lim.dtype); _pc, _pl = _ou(_pc, 0.038, 10.0), _ou(_pl, 0.004, 1.0)
        out = servo.duty(teacher.heights(h_lim, t) + _p0, teacher.heights(h_lim_next, t + dt) + _p0, term._hip_rod_len,
                         term._knee_rod_len, f_h, f_k, duty.laws["hip"].p, duty.laws["knee"].p, cap_h, cap_k,
                         hip_pins=pins, mount=mount)
        dh_raw, dk_raw = out["hip"]["duty"], out["knee"]["duty"]
    elif args.rowset == "sweep":''')
r('z_final = robot.data.root_pos_w[:, 2].clone()\nwall_s = time.time() - t_wall','''wall_s = time.time() - t_wall
torch.save({**{k: torch.stack(v) for k, v in REC.items()}, "limits": REC_LIM, "h_start": h_start.float().cpu(), "h_cmd": h_cmd.float().cpu(),
            "t_ramp": t_ramp.float().cpu(), "lift_t": lift_t.float().cpu(), "dt": dt, "nan": nan_seen}, out_dir / "rec.pt")
print("PROBE_SAVED", N, len(REC["frame"]), "ticks, nan", nan_seen, "wall", round(wall_s), "lifted", int(torch.isfinite(lift_t).sum()), flush=True)
sys.stdout.flush(); os._exit(0)''')
r("    teacher.step(t, lf, lifted, pivot_dz(), h_err=h_lim - h_true)","    teacher.step(t, lf, lifted, pivot_dz(), h_err=h_lim - h_true + _pc[:, 0].clamp(-0.075, 0.075).to(h_true.dtype))")
open(OUT, 'w').write(s)
