"""P6b PR 3 scratch, kept as run (results in ../results/pr3_yaw_ensemble.json), batched: the 12-17 yaw pulses through N robots drawn from the yaw priors (triangular), at the log's VREF
with the VREF factor drawn triangular(2.64, 3.3, 3.96). Per pulse: count p5/p50/p95, the share that moves, the log's
percentile; the mean reading likewise. Usage: python yaw_ens2.py <worktree> [i_idle_lo] [N] [i_idle_centre]"""
import sys, importlib.util, math, json
import torch
WT = sys.argv[1]
TOOL = WT + "/parkour/parkour_tasks/parkour_tasks/crab_hex_omni_task/experiments/tools/duty_replay.py"
spec = importlib.util.spec_from_file_location("dr", TOOL); dr = importlib.util.module_from_spec(spec); sys.modules["dr"] = dr; spec.loader.exec_module(dr)
da = dr._load("duty_actuator__replay", dr.DUTY_PY)
lo_o = float(sys.argv[2]) if len(sys.argv) > 2 and sys.argv[2] != "-" else None
N = int(sys.argv[3]) if len(sys.argv) > 3 else 1024
c_o = float(sys.argv[4]) if len(sys.argv) > 4 else None
CAP = "/home/nickmagus/krabby/plans/orin-stand-net/robot-tests/2026-12-17-yaw-m1-pulses.candump"
rows = dr.read_rows(CAP, None)
s = dr.joint_series(rows, 2, 1, "hall")
pri = dict(da.motor_priors("z5d120", "yaw"))
if lo_o is not None or c_o is not None:
    c, lo, hi, src = pri["i_idle"]; pri["i_idle"] = (c if c_o is None else c_o, lo if lo_o is None else lo_o, hi, src)
    kf, i0, fs = pri["k_f"][0], pri["i_idle"][0], pri["f_stall"][0]
    pri["dead_band"] = (kf * i0 / (fs + kf * i0),) + tuple(pri["dead_band"][1:])
code = max(set(s["dac"]), key=s["dac"].count); vref = da.vref_mv_from_dac(code)
g = torch.Generator().manual_seed(7)
u = torch.rand((N, len(da.LAW_PARAMS) + 1), generator=g, dtype=torch.float64)
p = {}
for j, name in enumerate(da.LAW_PARAMS):
    c, lo, hi, _ = pri[name]
    if name == "dead_band" and c is None:
        continue
    p[name] = da.triangular(u[:, j], lo, c, hi).reshape(N, 1)
if "dead_band" not in p:   # centre from the motor's own constants, as the sampler
    k_f, i0, fs = p["k_f"], p["i_idle"], p["f_stall"]
    c_db = k_f * i0 / (fs + k_f * i0)
    lo, hi = pri["dead_band"][1], pri["dead_band"][2]
    j = list(da.LAW_PARAMS).index("dead_band")
    p["dead_band"] = torch.stack([da.triangular(u[i, j:j+1], lo, float(c_db[i]), hi) for i in range(N)]).reshape(N, 1)
fac = da.triangular(u[:, -1], 2.64, 3.3, 3.96).reshape(N, 1)
p["i_lim"] = fac * vref / 1000.0
law = da.DutyLaw(p)
duty = s["duty"]
t_start = min(duty[0][0], s["count"][0][0]) - 0.05
t_end = max(duty[-1][0], s["count"][-1][0]) + 0.05
dt = 0.001
n = int(math.floor((t_end - t_start) / dt)) + 1
x = torch.zeros(N, 1, dtype=torch.float64); xs = torch.zeros(n, N, dtype=torch.float64); rd = torch.zeros(n, N, dtype=torch.float64)
k = 0
for i in range(n):
    t = t_start + i * dt
    while k < len(duty) and duty[k][0] <= t + 1e-9:
        law.command(torch.full((N, 1), float(duty[k][1]), dtype=torch.float64)); k += 1
    x = x + law.step(dt)
    xs[i] = x[:, 0]; rd[i] = law.reading_ma[:, 0]
upc = 2 * math.pi / 981.0
def at(arr, t):
    i = int(math.floor((t - (t_start + dt)) / dt + 1e-9)); return arr[min(max(i, 0), n - 1)]
count0 = dr._at(s["count"], t_start + 0.05, s["count"][0][1])
def pct(v, q): return float(torch.quantile(v, q / 100))
out = {"vref_mv": vref, "i_idle": pri["i_idle"][:3], "N": N, "pulses": []}
for (t0, t1, d) in dr.pulses(duty):
    logged = abs(dr._at(s["count"], t1 + dr.SETTLE_S) - dr._at(s["count"], t0 - 1e-6, count0))
    moved = ((at(xs, t1 + dr.SETTLE_S) - at(xs, t0 - 1e-6)) / upc).abs()
    ts = [t for t, _ in s["current"] if t0 + dr.CURRENT_SKIP_S <= t <= t1]
    cl = [v for t, v in s["current"] if t0 + dr.CURRENT_SKIP_S <= t <= t1]; cl = sum(cl) / len(cl)
    cm = torch.stack([at(rd, t) for t in ts]).mean(0)
    out["pulses"].append({"duty": d, "logged": logged, "moves": float((moved > 0.5).double().mean()),
        "p5": round(pct(moved, 5), 1), "p50": round(pct(moved, 50), 1), "p95": round(pct(moved, 95), 1),
        "log_pct": round(100 * float((moved < logged).double().mean() + 0.5 * (moved == logged).double().mean()), 1),
        "cur_logged": round(cl, 1), "cur_p5": round(pct(cm, 5), 1), "cur_p50": round(pct(cm, 50), 1), "cur_p95": round(pct(cm, 95), 1),
        "cur_log_pct": round(100 * float((cm < cl).double().mean()), 1)})
print(json.dumps(out))
