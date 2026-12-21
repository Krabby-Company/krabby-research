"""P6b PR 3 review round 1 (the reviewer's scratch analysis, kept as run): on #45's rise probe
(``plans/orin-stand-net/P6-duty-retrain/review-evidence/pr45/review2/rise2.py``; its rise.npz, ~50 MB, not committed),
each hip rod at full duty for at least 0.3 s: the time to 63 % of its own settled speed, gross and net of its drawn
breakaway. Usage: python pr3_t63_loaded_isaac.py <rise2 out dir> ...; output in ../results/pr3_t63_loaded_isaac.txt."""
import numpy as np, json, sys
def go(D):
    d = np.load(D + "/rise.npz"); meta = json.load(open(D + "/meta.json"))
    T0, dt = int(d["T0"]), float(d["dt"]); G = meta["groups"]
    hp = {k[3:]: d[k] for k in d.files if k.startswith("hp_")}
    print(D.split("scratchpad/")[-1])
    for g in ("B", "D", "G"):
        a, b = G[g]; s0 = T0 * 4
        V = np.abs(d["hip_dx"][s0:, a:b]) / dt; AP = d["hip_applied"][s0:, a:b]
        rows = []
        for e in range(b - a):
            for j in range(6):
                ap = AP[:, e, j]; nz = np.nonzero(np.abs(ap) >= 0.99)[0]
                if len(nz) == 0: continue
                i0 = nz[0]; run = 0
                while i0 + run < len(ap) and abs(ap[i0 + run]) >= 0.99 and np.sign(ap[i0 + run]) == np.sign(ap[i0]): run += 1
                if run * dt < 0.3: continue
                v = V[i0:i0 + run, e, j]; n = int(0.3 / dt)
                settled = np.median(v[int(0.2 / dt):n])
                if settled < 0.02 * hp["v_max"][a + e, j]: continue            # a stalled rod has no rise to time
                k = np.nonzero(v[:n] >= 0.63 * settled)[0]
                rows.append(((k[0] + 1) * dt, hp["t_brk"][a + e, j], hp["t_ramp"][a + e, j], settled / hp["v_max"][a + e, j]))
        o = np.array(rows)
        if len(o) == 0: print("  ", g, "no rods at full duty for 0.3 s"); continue
        net = o[:, 0] - o[:, 1]
        print(f"   {g}: {len(o)} hip rods at full duty >= 0.3 s and moving; time to 63% of own settled speed, ms p10/p50/p90 {(np.percentile(o[:,0],[10,50,90])*1e3).round(0)}; net of drawn t_brk {(np.percentile(net,[10,50,90])*1e3).round(0)}; drawn t_brk p50 {np.median(o[:,1])*1e3:.0f} t_ramp p50 {np.median(o[:,2])*1e3:.0f} ms; settled speed / v_max p50 {np.median(o[:,3]):.2f}")
for D in sys.argv[1:]: go(D)
