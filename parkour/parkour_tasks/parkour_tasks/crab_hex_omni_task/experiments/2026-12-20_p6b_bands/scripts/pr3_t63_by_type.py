"""P6b PR 3: the in-air 63 % rise per actuator type at a fixed lever (mid-window), main's coupling and this PR's;
output in ../results/pr3_t63_by_type.txt. The hip's lever-by-lever figures are pr3_t63_window_toy.py's."""
import sys, math, numpy as np, torch
from pathlib import Path
HERE = Path(__file__).resolve().parent
REPO = str(HERE.parents[6])   # the checkout
sys.argv = [sys.argv[0], REPO]
exec(open(HERE / 'pr3_t63_toy.py').read())
sys.path.insert(0, REPO + "/tests/unit")
import test_duty_actuator as T
lk = T.linkage
th = lk.hip_angle_from_length(torch.tensor([(lk.HIP_LEN_MIN_M + lk.HIP_LEN_MAX_M) / 2]))
tk = lk.knee_angle_from_length(torch.tensor([(lk.KNEE_LEN_MIN_M + lk.KNEE_LEN_MAX_M) / 2]), th)
arm_h = float(lk.hip_moment_arm(th)); arm_k = abs(float(lk.knee_moment_arm(th, tk, mount=lk.DEFAULT_KNEE_MOUNT)))
def t63(motor, role, arm, k, D, inertia, mode):
    c0, P = pri(motor, role); q = dict(c0); q["t_brk"] = 0.0
    o = run(q, lambda i: 1.0 if i == 0 else None, 400, arm, k, D, inertia, 0.0, mode=mode)
    v = o[:, 1]; vm = q["v_max"]
    return DT * (int(np.argmax(v >= 0.63 * vm)) + 1) if (v >= 0.63 * vm).any() else float("nan"), q["t_ramp"]
print("arms mm: hip %.1f knee %.1f" % (arm_h * 1e3, arm_k * 1e3))
for name, motor, role, arm, k, D in (("hip SLA08", "sla08", "hip", arm_h, 16000., 600.), ("knee YH8", "yh8", "knee", arm_k, 6000., 200.)):
    for I in (0.05, 0.2, 1.0):
        a, tr = t63(motor, role, arm, k, D, I, "base"); b, _ = t63(motor, role, arm, k, D, I, "fix")
        print(f"{name} I {I}: t63 main {a*1e3:.0f} ms, now {b*1e3:.0f} ms (drawn t_ramp {tr*1e3:.0f} ms + wake 4)")
# yaw: the cam's velocity target is the law at no load (no PD coupling)
c0, P = pri("z5d120", "yaw"); q = dict(c0); q["t_brk"] = 0.0
p = {n: torch.full((1, 1), float(q[n]), dtype=torch.float64) for n in da.LAW_PARAMS}
law = da.DutyLaw(p, travel_limits=False); law.command(torch.ones(1, 1, dtype=torch.float64))
vs = []
for i in range(400):
    law.step(0.005); vs.append(float(law.speed))
vs = np.array(vs); print("yaw t63 %.0f ms (drawn t_ramp %.0f ms + wake 4)" % (0.005 * (int(np.argmax(vs >= 0.63 * q['v_max'])) + 1) * 1e3, q['t_ramp'] * 1e3))
