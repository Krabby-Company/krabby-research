"""P6b PR 3 review round 1 (the reviewer's scratch script, kept as run): the SLA08 hip's lever over sn3's feasible map
(PR D's q_sla08_nominal.json) for the belly stand, the table rise and the whole map, nominal pins, the pin-draw corners
and the 12-18 measured mount; and the rod past which the nominal lever is under 45 mm. Output in
../results/pr3_hip_levers.txt."""
import os, sys, importlib.util, math, itertools, json
os.environ["KRABBY_LEG_GEOMETRY"] = "hw_2026_11_24_sla08"
REPO = str(__import__("pathlib").Path(__file__).resolve().parents[7])
sys.path.insert(0, REPO)
import torch
spec = importlib.util.spec_from_file_location("tda", REPO + "/tests/unit/test_duty_actuator.py")
tda = importlib.util.module_from_spec(spec); sys.modules["tda"] = tda; spec.loader.exec_module(tda)
lk = tda.linkage
q = json.load(open(REPO + "/parkour/parkour_tasks/parkour_tasks/crab_hex_omni_task/experiments/2026-12-18_p6a2_duty_plant/results/q_sla08_nominal.json"))
rows = [r for r in q["rows"] if r["feasible"]]
IN = 0.0254
u0, d0, r0, p0 = lk.nominal_hip_pins()
print("nominal pins", u0/IN, d0/IN, r0/IN, p0)
def lever(h_lo, h_hi, pins=None):
    th = torch.tensor([r["hip_rad"] for r in rows if h_lo - 1e-9 <= r["h_m"] <= h_hi + 1e-9], dtype=torch.float64)
    a = lk.hip_moment_arm(th) if pins is None else lk.hip_moment_arm(th, pins=pins)
    L = lk.hip_actuator_length(th) if pins is None else lk.hip_actuator_length(th, pins)
    return float(a.min()), float(a.max()), float(L.min()), float(L.max())
spans = {"belly stand 0.50-0.94 m": (0.5, 0.94), "table rise 0.68-0.87 m (22.5-24 in table, legs from h-2in, rise 2-4 in)": (0.68, 0.87), "whole feasible map 0.50-1.345 m": (0.5, 1.345)}
for name, (a, b) in spans.items():
    lo, hi, Lmin, Lmax = lever(a, b)
    print(f"{name}: nominal lever {lo*1e3:.0f}-{hi*1e3:.0f} mm, rod {Lmin*1e3:.0f}-{Lmax*1e3:.0f} mm")
    worst = (9, 0, None)
    for su, sd, sr, sp in itertools.product((-1, 0, 1), repeat=4):
        pins = lk.HipPins(*(torch.tensor(x, dtype=torch.float64) for x in (u0 + su*1.25*IN, d0 + sd*1.5*IN, r0 + sr*0.5*IN, p0 + sp*math.radians(5.0))))
        lo, hi, Lmin, Lmax = lever(a, b, pins)
        if lo < worst[0]: worst = (lo, hi, (su, sd, sr, sp), Lmin, Lmax)
    print(f"   pin-draw corners (u 1.25, d 1.5, r 0.5 in, phase 5 deg): least lever {worst[0]*1e3:.0f} mm (range to {worst[1]*1e3:.0f}) at corner {worst[2]}, rod {worst[3]*1e3:.0f}-{worst[4]*1e3:.0f} mm")
    mm = lk.HipPins(*(torch.tensor(x, dtype=torch.float64) for x in (u0 - 1.06*IN, d0 + 0.38*IN, r0, p0)))
    lo, hi, Lmin, Lmax = lever(a, b, mm)
    print(f"   measured mount 12-18: lever {lo*1e3:.0f}-{hi*1e3:.0f} mm, rod {Lmin*1e3:.0f}-{Lmax*1e3:.0f} mm")
# rod at which lever = 45 mm (nominal)
L = torch.linspace(0.45, 0.65, 2001, dtype=torch.float64)
a = lk.hip_moment_arm(lk.hip_angle_from_length(L))
i = int((a < 0.045).nonzero()[0]); print("nominal lever < 45 mm from rod", float(L[i])*1e3, "mm, hip deg", math.degrees(float(lk.hip_angle_from_length(L[i]))))
print("sim hip limits deg", lk.dims.HIP_SIM_LIMITS_DEG, "feasible h top hip deg", rows[-1]["hip_deg"], "rod", rows[-1]["hip_rod_m"])
