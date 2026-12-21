"""P6b PR 3 scratch, kept as run: a single-joint CPU toy of Isaac's loop (the duty law, the joint PD, an inertia),
used by pr3_t63_by_type.py. mode "base" = main's coupling D / arm^2, "fix" = this PR's (D + k dt) / arm^2 and read;
"est" / "est2" = the follow estimator tried and dropped (RECORD, F1). argv[1] = the checkout."""
import sys, math, itertools
import numpy as np, torch
import importlib.util
WT = sys.argv[1]
spec = importlib.util.spec_from_file_location("da", WT + "/parkour/parkour_tasks/parkour_tasks/crab_hex_forward_task/mdp/duty_actuator.py")
da = importlib.util.module_from_spec(spec); sys.modules["da"] = da; spec.loader.exec_module(da)
DT = 0.005
def run(params, duty_fn, steps, arm, k, D, inertia, load0, kc=0.0, effort=1000.0, mode="base", thr=1e-4, beta=1.0):
    p = {n: torch.full((1, 1), float(params[n]), dtype=torch.float64) for n in da.LAW_PARAMS}
    law = da.DutyLaw(p)
    th = load0 * arm / k * -1.0
    w = 0.0; L = 0.0; est = load0 * arm; w_old = 0.0
    G = DT * (D + k * DT)
    Qp = None; dwp = None; rho = 0.0
    out = []
    for i in range(steps):
        d = duty_fn(i)
        if d is not None:
            law.command(torch.tensor([[d]], dtype=torch.float64))
        tau = est - k * DT * w
        if mode != "base":
            tau = tau - D * (w - w_old)
        f = tau / arm
        c = D / arm ** 2 if mode != "fix" else (D + k * DT) / arm ** 2
        if mode in ("est", "est2"):
            Q = DT * (est - k * DT * w_old); dw = w - w_old
            if Qp is not None:
                dQ = Q - Qp; d2 = dw - dwp
                if abs(dQ) > thr:
                    r = min(max(G * d2 / dQ, 0.0), 1.0)
                    rho = rho + beta * (r - rho)
            Qp, dwp = Q, dw
            c = (c if mode == "est" else (D + k * DT) / arm ** 2) * (1.0 - rho)
        dx = float(law.step(DT, force=torch.tensor([[f]], dtype=torch.float64), force_per_speed=torch.tensor([[c]], dtype=torch.float64)))
        law.speed = torch.tensor([[dx / DT]], dtype=torch.float64)
        L += dx
        th_tgt, w_tgt = L / arm, dx / DT / arm
        est = max(-effort, min(effort, k * (th_tgt - th) + D * (w_tgt - w))); w_old = w
        fl = load0 + kc * (arm * (th + load0 * arm / k))
        tau_load = -fl * arm
        wn = (inertia * w + DT * (k * (th_tgt - th) + D * w_tgt + tau_load)) / (inertia + DT * D + DT ** 2 * k)
        w = wn; th += DT * w
        out.append((f, dx / DT, fl, float(law.current), w * arm, rho))
    return np.array(out)
def pri(motor, role): return {n: v[0] for n, v in da.motor_priors(motor, role).items() if n in da.LAW_PARAMS}, da.motor_priors(motor, role)
def metrics(o, tail=100):
    f, v = o[-tail:, 0], o[-tail:, 1]
    dv = np.diff(v); alt = float(np.mean(dv[1:] * dv[:-1] < -1e-12)) if len(dv) > 2 else 0.0
    return dict(v_mean=v.mean(), v_pp=v.max() - v.min(), f_mean=f.mean(), f_pp=f.max() - f.min(), alt=alt)
