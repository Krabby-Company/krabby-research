"""P6b PR 3 (F2): the substep (period-2) ripple in the modelled current on #45's SLA08 rise probe
(``plans/orin-stand-net/P6-duty-retrain/review-evidence/pr45/review2/rise2.py``; rise.npz not committed), branch and main;
x0.32 = the board's IIR (shift 3, 1 ms ADC) on a 100 Hz square. Run inline on 12-20 from the scratch folder holding the
two outputs; kept as run (``mv`` is computed but not applied: the percentiles are over every substep). Output in
../results/pr3_ripple.txt."""
import numpy as np, json
for D in ("final/rise2", "rise2_sla08_main"):
    d=np.load(D+"/rise.npz"); meta=json.load(open(D+"/meta.json")); T0=int(d["T0"])
    print(D, [k for k in d.files if "current" in k or "curr" in k][:5])
    for typ in ("hip","knee"):
        I=d[typ+"_current"][T0*4:]*1000.0   # mA
        p2=np.abs(I[2:]-2*I[1:-1]+I[:-2])/4
        mv=np.abs(d[typ+"_dx"][T0*4+1:-1])>0
        print("  ", typ, "substep period-2 current amp mA: p50 %.0f p90 %.0f p99 %.0f max %.0f; x0.32 board filter: p99 %.0f max %.0f" % (np.percentile(p2,50),np.percentile(p2,90),np.percentile(p2,99),p2.max(),0.32*np.percentile(p2,99),0.32*p2.max()))
