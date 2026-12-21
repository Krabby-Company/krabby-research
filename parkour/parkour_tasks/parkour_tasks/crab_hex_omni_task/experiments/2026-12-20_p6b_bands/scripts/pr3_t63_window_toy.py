"""P6b PR 3 review round 1 (the reviewer's scratch toy, kept as run): the SLA08 hip in the air through this branch's
DutyActuator (the unit tests' term), the rod moving in hw_2026_11_24_sla08's 450-650 mm window, duty 0 to 1 from each
rod length at joint inertia 0.05 / 0.2 / 1 kg m^2: the time to 63 % of the no-load speed. Output in
../results/pr3_t63_window_toy.txt."""
import os, sys, importlib.util, math
GEOM = os.environ.get("GEOM", "hw_2026_11_24_sla08")
if GEOM != "legacy":
    os.environ["KRABBY_LEG_GEOMETRY"] = GEOM
REPO = os.environ.get("REPO", str(__import__("pathlib").Path(__file__).resolve().parents[7]))
sys.path.insert(0, REPO)
import torch
spec = importlib.util.spec_from_file_location("tda", REPO + "/tests/unit/test_duty_actuator.py")
tda = importlib.util.module_from_spec(spec); sys.modules["tda"] = tda; spec.loader.exec_module(tda)
da, linkage = tda.da, tda.linkage
N, HIP = tda.N, tda.HIP_JOINTS
DT = 0.005

def toy(rod0, duty=1.0, inertia=0.2, steps=200, load_n=0.0, damping=600.0, stiffness=16000.0, hip_params=None, lim=None, verbose=False):
    t, d = tda._term(), tda._centred(tda._duty())
    d.reset(t, torch.arange(N)); tda._centred(d)
    hp = {**tda.SLA08_CENTRE, "t_brk": 0.0}
    hp.update(hip_params or {})
    for k, v in hp.items():
        d.laws["hip"].p[k][:] = float(v)
    t._hip_rod_len[:] = rod0
    t._asset.data.joint_damping[:, HIP] = damping
    t._asset.data.joint_stiffness[:, HIP] = stiffness
    mount = linkage.DEFAULT_KNEE_MOUNT
    th = linkage.hip_angle_from_length(t._hip_rod_len).double()
    tk = linkage.knee_angle_from_length(t._knee_rod_len, th.float(), mount=mount)
    w = torch.zeros_like(th)
    t._action_history_buf[:, -1, 0:6] = duty
    t._action_history_buf[:, -1, 6:12] = 0.0
    arm0 = linkage.hip_moment_arm(th.float()).double()
    th = th - load_n * arm0 / stiffness
    t._asset.data.applied_torque[:, HIP] = (load_n * arm0).float()
    law = d.laws["hip"]
    seen = []
    step = law.step
    def spy(dt, force=None, **kw):
        seen.append(force.clone()); return step(dt, force=force, **kw)
    law.step = spy
    out = []
    for i in range(steps):
        if i % 4 == 0:
            d.on_actions(t)
        d.begin_substep(t)
        dl = d.rod_dlam(t, "hip", th.float(), tk, mount, DT)
        d.rod_dlam(t, "knee", th.float(), tk, mount, DT)
        t._hip_rod_len += dl
        th_tgt = linkage.hip_angle_from_length(t._hip_rod_len).double()
        w_tgt = (dl.double() / DT) / linkage.hip_moment_arm(th_tgt.float()).double().clamp_min(1e-4)
        est = (stiffness * (th_tgt - th) + damping * (w_tgt - w)).clamp(-1000.0, 1000.0)
        t._asset.data.applied_torque[:, HIP] = est.float()
        tau_load = -load_n * linkage.hip_moment_arm(th.float()).double()
        w = (inertia * w + DT * (stiffness * (th_tgt - th) + damping * w_tgt + tau_load)) / (inertia + DT * damping + DT ** 2 * stiffness)
        th = th + DT * w
        t._asset.data.joint_vel[:, HIP] = w.float()
        out.append((float(seen[-1][0, 0]), float(law.speed[0, 0]), float(t._hip_rod_len[0, 0]), float(est[0,0]), float(w[0,0]), float(linkage.hip_moment_arm(th.float())[0,0])))
    return out, d

def t63(out, v_nl, frac=0.63):
    for i, o in enumerate(out):
        if abs(o[1]) >= frac * v_nl:
            return (i + 1) * DT
    return None

if __name__ == "__main__":
    print("geometry", linkage.LEG_GEOMETRY, "window", linkage.HIP_LEN_MIN_M, linkage.HIP_LEN_MAX_M)
    vmax = tda.SLA08_CENTRE["v_max"]
    print("centre", tda.SLA08_CENTRE)
    for rod in [0.45, 0.47, 0.50, 0.52, 0.55, 0.58, 0.60, 0.61, 0.62, 0.63, 0.635, 0.64, 0.642, 0.644, 0.646, 0.648]:
        arm = float(linkage.hip_moment_arm(linkage.hip_angle_from_length(torch.tensor(rod))))
        row = []
        for I in (0.05, 0.2, 1.0):
            o, _ = toy(rod, 1.0, I, steps=300)
            tt = t63(o, vmax)
            vpk = max(abs(x[1]) for x in o)
            row.append(f"I={I}: t63={'%.0f ms' % (tt*1e3) if tt else 'never'} vpk/vnl={vpk/vmax:.2f} end rod={o[-1][2]*1e3:.1f}")
        print(f"rod {rod*1e3:.0f} mm lever {arm*1e3:.1f} mm | " + " | ".join(row))
