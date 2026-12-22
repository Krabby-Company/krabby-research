#!/usr/bin/env python3
"""P6b PR 4: G1's inputs, every v0.3 log on this desktop as one file (``results/g1/g1_inputs.json``) for the ensemble
replay (``experiments/tools/duty_replay.py --g1``). Reads files only; opens no bus.

Each entry is one joint of one log: its duty, TELEMETRY counts and STATUS current as ``[(t, value)]``, its VREF and
count scale, and what G1 compares on it: pulses (count change, mean current, breakaway) and stroke legs (mid-stroke
speed, running current, breakaway). The sources, by how close they are to the board:

* **Real captures** (``candump -L``, every frame): the 12-17 yaw pulses on the robot's node 2
  (``plans/orin-stand-net/robot-tests/2026-12-17-yaw-m1-pulses.candump``) and P1's G4 on the bench (12-14,
  ``plans/orin-stand-net/P1-bench-runtime/run-20261214/g4/candump.log``: the SLA08 and the YH8 by stick at +-0.3).
* **P3a sitting 1's desk extracts** (``~/krabby/desk-e2e/p3a-s1-bench-20261218/``), because its run logs
  (``000007-6dbfcfacd4dd``, ``000008-6dbfcfacd4dd``) stay on the bench Orin (plan step 0 is Nick's; not copied):
  the stroke tool's own leg summaries (window, duty, start and end counts, and its mid-stroke speed, computed on the
  Orin once per 20 ms tick from the newest 20 Hz TELEMETRY), the commissioning routine's 20 Hz traces, and the traces
  the sitting printed (2 Hz for run 7, 4 Hz for run 11, ~3 Hz for run 12, 20 Hz for parts of run 3 and the stick
  jogs). A stroke's duty is the routine's constant duty over its leg window at 50 Hz.

Left out, with why, in ``excluded``. Run: ``python g1_inputs.py [--out results/g1/g1_inputs.json]``.
"""
from __future__ import annotations

import argparse
import ast
import hashlib
import importlib.util
import json
import math
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
TOOLS = HERE.parents[1] / "tools"
PLANS = Path.home() / "krabby" / "plans" / "orin-stand-net"
EVID = Path.home() / "krabby" / "desk-e2e" / "p3a-s1-bench-20261218"
YAW_CAPTURE = PLANS / "robot-tests" / "2026-12-17-yaw-m1-pulses.candump"
P1_CAPTURE = PLANS / "P1-bench-runtime" / "run-20261214" / "g4" / "candump.log"

#: Counts per law unit (m for the rods, rad for the yaw) and where each scale comes from.
YH8_CPM = 10.5807          # types.yh8.counts_per_mm, written at Y22 (switch to switch 2150 counts / 203.2 mm)
SLA08_CPM = 2.96           # 592 counts / 200 mm switch to switch (Y17); not recorded (held): measured, unverified
YAW_CPT = 981.0            # hall counts per cam turn (12-17; P6a2's replay)
SCALE_SRC = {"yh8": "types.yh8.counts_per_mm 10.5807 (P3a Y22: 2150 counts / 203.2 mm; calipers agree within 0.35 %)",
             "sla08": "2.96 counts/mm (P3a Y17: 592 counts / 200 mm switch to switch; the SLA08's record held, its pot "
                      "drifts and lags by direction: measured, unverified)",
             "z5d120": "981 hall counts per cam turn (12-17; P6a2's replay, given on its command line: unverified)"}
#: The routine's still tolerance (``firmware/stm/routines.py`` STILL_COUNTS): a count within this of its start is still.
STILL = {"pot": 3, "hall": 1}
DAC_1000, DAC_500 = 1254, 627

LEG_RE = re.compile(r"^([-+]) leg at duty ([-+]?[0-9.]+): (-?\d+) -> (-?\d+) \(([-+]?\d+)\), (.*?), peak ([0-9.]+) mA, "
                    r"speed ([0-9.]+|-) counts/s, t ([0-9.]+) to ([0-9.]+)")


def _dr():
    name = "duty_replay__g1in"
    if name not in sys.modules:
        spec = importlib.util.spec_from_file_location(name, TOOLS / "duty_replay.py")
        mod = importlib.util.module_from_spec(spec)
        sys.modules[name] = mod
        spec.loader.exec_module(mod)
    return sys.modules[name]


def sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def stroke_legs(name: str) -> list[dict]:
    """The stroke tool's printed legs (``y14-stroke.txt`` etc.)."""
    out = []
    for ln in (EVID / name).read_text().splitlines():
        m = LEG_RE.match(ln.strip())
        if m:
            out.append({"duty": float(m.group(2)), "start": int(m.group(3)), "end": int(m.group(4)),
                        "outcome": m.group(6), "peak_ma": float(m.group(7)),
                        "speed_cps": None if m.group(8) == "-" else float(m.group(8)),
                        "t0": float(m.group(9)), "t1": float(m.group(10))})
    return out


#: G1's one known exception (Nick 12-21, "undo the knee, keep the yaw"): run 14's + leg at 200 mV stays in the verdict,
#: never counted as a pass, also now that it lands inside (Nick 12-22).
SEEK_200MV_EXCEPTION = (
    "Nick 12-21: the stroke ran at its current limit ({peak} mA peak against 0.66 A nominal at 200 mV; P3a-RESULTS: "
    "'At 200 mV the current limit slowed it'; 261-262 counts/s at 300 and 1000 mV). The law has no current-limited "
    "speed, and training draws knee VREFs from 1000 to 3000 mV; the YH8's speed band was not widened for it. With the "
    "YH8's idle current drawn up to 0.9 A (Nick 12-22) it lands inside only because some drawn knees can't move at a "
    "0.66 A limit and count as 0 counts/s, not because the model matches the log: it stays an exception")
#: The yaw pulses are shown, not judged (Nick 12-22).
YAW_NOT_JUDGED = (
    "Nick 12-22: the yaw's true current limit in the 12-17 pulses isn't known. The board read 0.62-0.99 A at a nominal "
    "0.33 A (99.7 mV), on the pin its limiter trips on, so the replay can't be given the right limit. P3d compares the "
    "reading with the limit at 100 mV and higher")


def seek_legs() -> list[dict]:
    """Run 14's legs from the routine_end event (``y23b-events.txt``; the printed line is cut after the steps, so the
    legs are read one dict at a time) with each step's VREF."""
    line = next(ln for ln in (EVID / "y23b-events.txt").read_text().splitlines() if "'run': 14, 'reason'" in ln)
    out = []
    for step in re.finditer(r"'vref_mv': (\d+), 'floor_ma'.*?'legs': \[(.*?)\]\}", line):
        for d in re.finditer(r"\{'sign'[^{}]*\}", step.group(2)):
            leg = ast.literal_eval(d.group(0))
            out.append({"duty": leg["duty"], "start": leg["start"], "end": leg["end"], "outcome": leg["end_class"],
                        "peak_ma": leg["peak_ma"], "speed_cps": leg["speed_cps"], "t0": leg["t0"], "t1": leg["t1"],
                        "vref_mv": int(step.group(1))})
    return out


def steady_duty(legs: list[dict], pad: float = 0.3) -> list:
    """SET_DUTY at 50 Hz: each leg's duty over its window, 0 between and ``pad`` s either side."""
    t_a, t_b = min(lg["t0"] for lg in legs) - pad, max(lg["t1"] for lg in legs) + pad
    out = []
    for k in range(int((t_b - t_a) / 0.02) + 1):
        t = t_a + 0.02 * k
        d = next((lg["duty"] for lg in legs if lg["t0"] - 1e-6 <= t <= lg["t1"] + 1e-6), 0.0)
        out.append([round(t, 6), d])
    # each leg's own first and last frame at its printed stamps
    for lg in legs:
        out += [[lg["t0"], lg["duty"]], [lg["t1"], lg["duty"]]]
    out.sort()
    return out


def leg_items(legs, speed_src, resolution):
    nxt = [lg["t0"] for lg in legs[1:]] + [math.inf]
    return [{"t0": lg["t0"], "t1": lg["t1"], "t_read": min(lg["t1"] + 0.3, t_next - 1e-3), "duty": lg["duty"],
             "start": lg["start"], "end": lg["end"], "outcome": lg["outcome"], "speed_cps": lg["speed_cps"],
             "speed_source": speed_src, "telemetry": resolution} for lg, t_next in zip(legs, nxt)]


def base(name, log, source, motor, role, feedback, joint, vref_mv, vref_src, cpu, scale):
    return {"name": name, "log": log, "source": source, "motor": motor, "role": role, "feedback": feedback,
            "joint": joint, "vref_mv": vref_mv, "vref_source": vref_src, "counts_per_unit": cpu,
            "count_scale": scale, "still_counts": STILL[feedback], "travel_limits": None,
            "duty": [], "count": [], "current": [], "pulses": [], "legs": []}


def from_capture(dr, path: Path, leg: int, joint: int, feedback: str, since=None, until=None) -> dict:
    s = dr.joint_series(dr.read_rows(str(path), None), leg, joint, feedback)
    keep = lambda t: (since is None or t >= since) and (until is None or t <= until)  # noqa: E731
    return {k: [[t, v] for t, v in s[k] if keep(t)] for k in ("duty", "count", "current")} | {"dac": s["dac"]}


def same_sign_legs(duty, count, min_travel=20):
    """Runs of same-sign nonzero duty (gaps under the watchdog) with the count's travel over them (stick logs)."""
    out, cur = [], None
    for t, d in duty:
        s = (d > 0) - (d < 0)
        if s and cur and s == cur["s"] and t - cur["t1"] < 0.25:
            cur["t1"] = t
            continue
        if cur:
            out.append(cur)
        cur = {"s": s, "t0": t, "t1": t} if s else None
    if cur:
        out.append(cur)
    legs = []
    for k, lg in enumerate(out):
        # read the end 0.3 s on (the coast), or at the next leg's start if that comes first
        lg["t_read"] = min(lg["t1"] + 0.3, out[k + 1]["t0"] - 1e-3) if k + 1 < len(out) else lg["t1"] + 0.3
        before = [c for t, c in count if t <= lg["t0"]]
        after = [c for t, c in count if t <= lg["t_read"]]
        if not before or not after:
            continue
        lg["start"], lg["end"] = before[-1], after[-1]
        if abs(lg["end"] - lg["start"]) >= min_travel:
            legs.append(lg)
    return legs


def build() -> dict:
    dr = _dr()
    da = dr._load("duty_actuator__replay", dr.DUTY_PY)
    entries, excluded = [], []
    # --- the 12-17 yaw pulses (real capture) ---------------------------------------------------------------------
    s = from_capture(dr, YAW_CAPTURE, 2, 1, "hall")
    code = max(set(s["dac"]), key=s["dac"].count)
    e = base("yaw_m1_2026_12_17", "the 12-17 yaw pulses on the robot's node 2, M1 (z5d120, unhooked from the leg)",
             {"file": YAW_CAPTURE.name, "sha256": sha(YAW_CAPTURE), "kind": "candump -L, real (every frame)"},
             "z5d120", "yaw", "hall", "2.1", round(da.vref_mv_from_dac(code), 2), f"STATUS J1_DAC_CODE {code}",
             YAW_CPT / (2 * math.pi), SCALE_SRC["z5d120"])
    e.update(duty=s["duty"], count=s["count"], current=s["current"])
    e["pulses"] = [{"t0": t0, "t1": t1, "duty": d, "telemetry": "20 Hz"} for t0, t1, d in dr.pulses(
        [tuple(x) for x in s["duty"]])]
    e["note"] = "the count ran against the duty's sign (P3d's question); G1 compares magnitudes"
    e["not_judged"] = YAW_NOT_JUDGED
    entries.append(e)
    # --- P3a sitting 1: the commissioning pulses (the routine's 20 Hz traces) ---------------------------------------
    for name, src, motor, feedback, joint, run, only in (
            ("p3a_s1_commission_sla08_y11b", "y11b-commission.txt", "sla08", "pot", 1, "000007 commission run 2", None),
            ("p3a_s1_commission_yh8_y12b", "y12b-commission.txt", "yh8", "hall", 2, "000007 commission run 5", None),
            ("p3a_s1_commission_yh8_y12", "y12-commission.txt", "yh8", "hall", 2, "000007 commission run 4", -1)):
        text = (EVID / src).read_text()
        blocks = re.split(r"^([-+])0\.3 pulse:.*$", text, flags=re.M)
        e = base(name, f"P3a sitting 1, commissioning {motor} ({run}) at 500 mV, +-0.3 for 0.4 s",
                 {"file": src, "sha256": sha(EVID / src), "kind": "the commissioning routine's printed trace (20 Hz "
                  "TELEMETRY / STATUS as the routine sampled them), the duty rebuilt from the routine "
                  "(routines.PULSE_S 0.4 s at PULSE_DUTY 0.3, from the trace's t 0)"},
                 motor, "hip" if motor == "sla08" else "knee", feedback, f"1.{joint}", 500.0,
                 "the commissioning VREF (P3a sitting 1 record; DAC 627)",
                 (SLA08_CPM if motor == "sla08" else YH8_CPM) * 1000.0, SCALE_SRC[motor])
        t_base = 0.0
        for k in range(1, len(blocks), 2):
            sign = 1 if blocks[k] == "+" else -1
            rows = [ln.split() for ln in blocks[k + 1].splitlines() if re.match(r"^\s*[0-9.]+\s+-?\d+", ln)]
            col = 1 if feedback == "pot" else 2
            if only is not None and sign != only:
                excluded.append({"log": f"{name} + pulse", "why": "the + pulse read 0 mA and the hall stayed at 0: "
                                 "the rod already at its + end switch (the long end; Y12b re-ran 54 counts in)"})
                t_base += 2.0
                continue
            for r in rows:
                t = t_base + float(r[0])
                e["count"].append([t, int(r[col])])
                e["current"].append([t, float(r[3])])
            for j in range(21):
                t = t_base + 0.02 * j
                e["duty"].append([round(t, 6), sign * 0.3 if j < 20 else 0.0])
            e["pulses"].append({"t0": t_base, "t1": t_base + 0.38, "duty": sign * 0.3, "telemetry": "20 Hz"})
            t_base += 2.0
        entries.append(e)
    excluded.append({"log": "P3a Y11 (commission 1.1, first attempt)", "why": "motor power off (Nick, 11:19): no "
                     "current, every sensor 0"})
    # --- P3a sitting 1: the strokes (the stroke tool's legs; traces where printed) ----------------------------------
    tool = "the stroke tool's speed (routines.Stroke._speed: 10-90 % of the leg's travel, sampled once per 20 ms " \
           "tick holding the newest 50 ms TELEMETRY frame, on the Orin)"
    # YH8, 1.2, hall
    yh8 = [("p3a_s1_run8_yh8_y14", "y14-stroke.txt", 1000.0), ("p3a_s1_run9_yh8_y15", "y15-stroke.txt", 1000.0),
           ("p3a_s1_run10_yh8_y16", "y16-stroke.txt", 1000.0), ("p3a_s1_run13_yh8_y23a", "y23a-stroke.txt", 1000.0)]
    for name, src, vref in yh8:
        legs = stroke_legs(src)
        dropped = [lg for lg in legs if lg["speed_cps"] is None]
        for lg in dropped:
            excluded.append({"log": f"{name} {'+' if lg['duty'] > 0 else '-'} leg", "why": "it never left its start "
                             "(at its - switch already): no mid-stroke speed"})
        legs = [lg for lg in legs if lg["speed_cps"] is not None]
        e = base(name, f"P3a sitting 1, YH8 stroke, {src[:3].upper()} ({name.split('_')[2]} of 000007)",
                 {"file": src, "sha256": sha(EVID / src), "kind": "the stroke tool's leg summary"}, "yh8", "knee",
                 "hall", "1.2", vref, "the stroke's --vref", YH8_CPM * 1000.0, SCALE_SRC["yh8"])
        e["duty"] = steady_duty(legs)
        e["legs"] = leg_items(legs, tool, None)
        entries.append(e)
    legs = seek_legs()
    for vref in sorted({lg["vref_mv"] for lg in legs}):
        sub = [lg for lg in legs if lg["vref_mv"] == vref]
        e = base(f"p3a_s1_run14_yh8_seek_{vref}mv", f"P3a sitting 1, YH8 seek search (run 14 of 000007), the {vref} "
                 "mV step", {"file": "y23b-events.txt", "sha256": sha(EVID / "y23b-events.txt"),
                             "kind": "the routine_end event's legs"},
                 "yh8", "knee", "hall", "1.2", float(vref), "the seek step's VREF", YH8_CPM * 1000.0,
                 SCALE_SRC["yh8"])
        e["duty"] = steady_duty(sub)
        e["legs"] = leg_items(sub, tool, None)
        if vref == 200:
            for item, lg in zip(e["legs"], sub):
                if lg["duty"] > 0:
                    item["known_exception"] = SEEK_200MV_EXCEPTION.format(peak=round(lg["peak_ma"]))
        entries.append(e)
    # run 7 (Y13): STOPped mid-leg, so the tool printed no leg; the sitting's 2 Hz trace
    text = (EVID / "y13-report.txt").read_text()
    t_rs = float(re.search(r"routine_start ([0-9.]+) stop arrival ([0-9.]+)", text).group(1))
    t_stop = float(re.search(r"stop arrival ([0-9.]+)", text).group(1))
    e = base("p3a_s1_run7_yh8_y13", "P3a sitting 1, YH8 stroke Y13 (run 7 of 000007), STOPped after 4.7 s of its - leg",
             {"file": "y13-report.txt", "sha256": sha(EVID / "y13-report.txt"), "kind": "the sitting's 2 Hz trace "
              "(TELEMETRY and STATUS, 0.5 s apart); the drive's start between t+0.23 and t+0.73 s, taken at t+0.44 s "
              "where the count's line meets its start"},
             "yh8", "knee", "hall", "1.2", 1000.0, "the stroke's --vref", YH8_CPM * 1000.0, SCALE_SRC["yh8"])
    pts = [(t_rs + float(m.group(1)), int(m.group(2)), float(m.group(3))) for m in re.finditer(
        r"t\+(-?[0-9.]+) hall (-?\d+) duty [-0-9.]+ \|.*?\((\d+),", text)]
    e["count"] = [[t, c] for t, c, _ in pts]
    e["current"] = [[t, i] for t, _, i in pts]
    t0 = t_rs + 0.44
    e["legs"] = [{"t0": t0, "t1": t_stop, "duty": -0.3, "start": -52, "end": -675, "outcome": "STOP",
                  "speed_cps": None, "speed_source": "the tool's rule on the 2 Hz trace", "telemetry": "2 Hz"}]
    e["duty"] = steady_duty([{"t0": t0, "t1": t_stop, "duty": -0.3}])
    entries.append(e)
    # SLA08, 1.1, pot (the runs P6a2 rebuilt, plus run 12)
    traces = {"y17": "y17-trace.txt", "ps1": "ps1-trace.txt", "y18": "y18-trace.txt"}
    for name, src, trace, run in (("p3a_s1_run11_sla08_y17", "y17-stroke.txt", "y17", "run 11 of 000007"),
                                  ("p3a_s1_run12_sla08_y18", "y18-stroke.txt", "y18", "run 12 of 000007"),
                                  ("p3a_s1_run1_sla08_y18b", "y18b-stroke.txt", None, "run 1 of 000008"),
                                  ("p3a_s1_run2_sla08_y18c", "y18c-stroke.txt", None, "run 2 of 000008"),
                                  ("p3a_s1_run3_sla08_ps1", "ps1-stroke.txt", "ps1", "run 3 of 000008")):
        legs = stroke_legs(src)
        files = [src] + ([traces[trace]] if trace else [])
        e = base(name, f"P3a sitting 1, SLA08 stroke ({run}) at 1000 mV, duty 0.5",
                 {"file": ", ".join(files), "sha256": ", ".join(sha(EVID / f) for f in files),
                  "kind": "the stroke tool's leg summary" + (f"; the sitting's printed trace ({traces[trace]})"
                                                              if trace else "")},
                 "sla08", "hip", "pot", "1.1", 1000.0, "the stroke's --vref (STATUS DAC 1254)", SLA08_CPM * 1000.0,
                 SCALE_SRC["sla08"])
        if trace:
            for ln in (EVID / traces[trace]).read_text().splitlines():
                m = re.match(r"^\s*([0-9.]+) pot\s+(-?\d+) duty [-+0-9.]+\s+mA[^(]*\((\d+),", ln)
                m2 = re.match(r"^\s*([0-9.]+) cur (\d+)\s+pot (-?\d+)", ln)
                if m:
                    e["count"].append([float(m.group(1)), int(m.group(2))])
                    e["current"].append([float(m.group(1)), float(m.group(3))])
                elif m2:
                    e["count"].append([float(m2.group(1)), int(m2.group(3))])
                    e["current"].append([float(m2.group(1)), float(m2.group(2))])
        e["duty"] = steady_duty(legs)
        res = {"y17": "4 Hz", "y18": "about 3.3 Hz", "ps1": "20 Hz over the leg's last 0.5 s"}.get(trace)
        e["legs"] = leg_items(legs, tool, res)
        if name.endswith("y18") or name.endswith("ps1"):
            e["note"] = "the - leg ended at 'pot reads 0', with the rod still driving: the pot's dead zone at its - end"
        entries.append(e)
    # --- P3a sitting 1: the stick jogs at 500 mV, duty 0.27 (run log 000008) ---------------------------------------
    for name, files, t0, t1, d, what in (
            ("p3a_s1_stick_ps2_sla08", ["ps2-up.txt", "ps2-plus-end.txt"], 543.973148, 550.953, 0.27,
             "stick + 7.0 s, pot 0 -> 594"),
            ("p3a_s1_stick_ps4_sla08", ["ps4-down2.txt"], 581.292636, 581.292636 + 38 * 0.02, -0.27,
             "stick - 0.8 s, pot 376 -> 309")):
        e = base(name, f"P3a sitting 1, SLA08 by the page's stick at the saved 500 mV ({what}; 000008)",
                 {"file": ", ".join(files), "sha256": ", ".join(sha(EVID / f) for f in files),
                  "kind": "the sitting's printed extract of the run log: SET_DUTY (every 10th frame printed; a steady "
                          "stream of one value), STATUS current and pot changes at 20 Hz"},
                 "sla08", "hip", "pot", "1.1", 500.0, "the commissioning VREF the sticks use (DAC 627)",
                 SLA08_CPM * 1000.0, SCALE_SRC["sla08"])
        pots, curs = {}, {}  # curs by the ms: PS2's two extracts overlap, one stamped to 6 decimals, one to 3
        for f in files:
            txt = (EVID / f).read_text()
            for m in re.finditer(r"^([0-9.]+) J1 current (\d+) mA", txt, flags=re.M):
                curs.setdefault(round(float(m.group(1)), 3), (float(m.group(1)), float(m.group(2))))
            for m in re.finditer(r"^([0-9.]+) cur (\d+)\s+pot (-?\d+)", txt, flags=re.M):
                curs.setdefault(round(float(m.group(1)), 3), (float(m.group(1)), float(m.group(2))))
                pots[float(m.group(1))] = int(m.group(3))
            lst = re.search(r"J1 pot changes \(t, pot, cur\): (\[.*\])", txt)
            if lst:
                for t, p, _c in ast.literal_eval(lst.group(1)):
                    pots[float(t)] = int(p)
        e["count"] = sorted([t, p] for t, p in pots.items())
        e["current"] = sorted([t, c] for t, c in curs.values() if t0 - 0.5 <= t <= t1 + 0.5)
        lg = {"t0": t0, "t1": t1, "duty": d}
        lg["start"] = [p for t, p in e["count"] if t <= t0][-1]
        lg["end"] = [p for t, p in e["count"] if t <= t1 + 0.5][-1]
        e["duty"] = steady_duty([lg])
        e["legs"] = [{**lg, "outcome": "stick released", "speed_cps": None,
                      "speed_source": "the tool's rule on the 20 Hz pot changes on file", "telemetry": "20 Hz"}]
        e["note"] = ("the pot list printed for PS2 stops at count 160 and resumes at 493 (ps2-plus-end), so its 10 % and "
                     "90 % marks (59, 535) are both on file; PS2 starts on the pot's 0 rail" if name.endswith("ps2")
                     else "complete pot changes over the leg")
        entries.append(e)
    excluded += [
        {"log": "P3a stick PS3 (000008, - 2.8 s, 594 -> 376)", "why": "the printed pot list stops before the rod "
         "moved, so its 10-90 % window isn't on file"},
        {"log": "P3a stick jogs R1, R2, R3 (000007)", "why": "each starts or ends on the pot's 0 rail, where the pot "
         "reads 0 with the rod still 5-6 mm from its end (Y18): their counts don't follow the rod there"}]
    # --- P1's G4 on the bench (12-14): the sticks at +-0.3, 1000 mV (real capture) ---------------------------------
    for joint, motor, feedback, lims in ((1, "sla08", "pot", (150, 450)), (2, "yh8", "hall", (200, 1950))):
        s = from_capture(dr, P1_CAPTURE, 1, joint, feedback)
        code = max(set(s["dac"]), key=s["dac"].count)
        e = base(f"p1_g4_{motor}_2026_12_14", f"P1's G4 on the bench Orin (12-14), M{joint} ({motor}) by the page's "
                 "stick, travel limits on", {"file": "P1-bench-runtime/run-20261214/g4/candump.log",
                                             "sha256": sha(P1_CAPTURE), "kind": "candump -L, real (every frame)"},
                 motor, "hip" if motor == "sla08" else "knee", feedback, f"1.{joint}",
                 round(da.vref_mv_from_dac(code), 2), f"STATUS J{joint}_DAC_CODE {code}",
                 (SLA08_CPM if motor == "sla08" else YH8_CPM) * 1000.0, SCALE_SRC[motor])
        e.update(duty=s["duty"], count=s["count"], current=s["current"], travel_limits=list(lims))
        legs = same_sign_legs([tuple(x) for x in s["duty"]], [tuple(x) for x in s["count"]])
        keep = lambda t: any(lg["t0"] - 1.0 <= t <= lg["t_read"] + 1.0 for lg in legs)  # noqa: E731
        e.update({k: [x for x in e[k] if keep(x[0])] for k in ("duty", "count", "current")})  # the legs' series only
        e["legs"] = [{"t0": lg["t0"], "t1": lg["t1"], "t_read": lg["t_read"], "duty": None, "start": lg["start"],
                      "end": lg["end"],
                      "outcome": "stick released or travel limit", "speed_cps": None,
                      "speed_source": "the tool's rule on the capture's 20 Hz TELEMETRY", "telemetry": "20 Hz"}
                     for lg in legs]
        e["note"] = (f"the saved travel limits {lims[0]}-{lims[1]} counts were on (the firmware refuses duty into them); "
                     "the stick's duty varies within a leg (the replay drives each robot with the logged stream). "
                     "Firmware: P1's HAL at ddfb5124; no firmware/stm/core or board commit between it and P3a's "
                     "6dbfcfac")
        if motor == "yh8":
            e["note"] += ("; the + legs stalled at hall 298 against something outside the actuator (P1 RESULTS, Miss 2; "
                          "P3a Y14 ran the same YH8 free end to end), so a + leg's speed is read up to that stall")
        entries.append(e)
    excluded.append({"log": "P1's G4, M3 (J3)", "why": "no motor attached (P1 RESULTS, finding 2)"})
    excluded.append({"log": "the 12-17 captures other than the pulses (hip-knee-plugged, pre-fuse-in, after-fuse-out, "
                     "pre-hal-stopped) and P1r's census captures", "why": "no nonzero SET_DUTY"})
    excluded.append({"log": "P3a sitting 2, P3b", "why": "no logs on this desktop (2026-12-21)"})
    excluded.append({"log": "P3a's run logs 000007 / 000008 themselves", "why": "on the bench Orin only (plan step "
                     "0, Nick's); G1 uses the desk extracts above"})
    return {"what": "G1's inputs (P6b PR 4): every v0.3 log on the desktop, one entry per joint per log",
            "script": "experiments/2026-12-20_p6b_bands/scripts/g1_inputs.py", "entries": entries,
            "excluded": excluded}


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", default=str(HERE.parent / "results" / "g1" / "g1_inputs.json"))
    a = ap.parse_args()
    doc = build()
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out).write_text(json.dumps(doc, separators=(",", ":")) + "\n")
    for e in doc["entries"]:
        print(f"{e['name']}: {len(e['duty'])} duty, {len(e['count'])} counts, {len(e['current'])} currents, "
              f"{len(e['pulses'])} pulses, {len(e['legs'])} legs, VREF {e['vref_mv']}")
    print(f"excluded: {len(doc['excluded'])}; wrote {a.out}")


if __name__ == "__main__":
    main()
