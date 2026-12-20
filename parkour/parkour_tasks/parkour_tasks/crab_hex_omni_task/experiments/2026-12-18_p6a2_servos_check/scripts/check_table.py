#!/usr/bin/env python3
"""P6a2 PR D: markdown tables from ``check_rise.py``'s ``check.json`` files (one per servo): the verdict per pass
number (``check_gates.py``), the random draws' spread, and every corner that misses a pass number, with what it
missed (with ``--repeats``, in how many of its copies).

  python3 check_table.py results/check_priv.json results/check_posture.json [--out results/check_summary.md]
"""
from __future__ import annotations

import argparse
import importlib.util
import json
from collections import defaultdict
from pathlib import Path

_spec = importlib.util.spec_from_file_location("_table_gates", Path(__file__).resolve().parent / "check_gates.py")
GATES = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(GATES)


def misses(e: dict) -> list[str]:
    """What one env missed (tilt is a pass number only on the centre; shown for the others as information)."""
    out = []
    if not e["G2_ok"]:
        out.append(f"rise {e['rise_err_in']:+.2f} in")
    if e["G3_unloaded"]:
        out.append(f"leg {e['longest_unloaded_after_liftoff_leg']} unloaded {e['longest_unloaded_after_liftoff_s']:.2f} s "
                   "after lift-off")
    if not e["six_loaded_top"]:
        legs = [k for k, x in enumerate(e["top_load_frac_min"]) if x < GATES.UNLOADED_FRAC]
        out.append(f"not six loaded at the top (legs {legs})")
    if e["G4_fell"]:
        out.append(f"fell (|roll|,|pitch| {e['worst_abs_roll_pitch_deg']:.1f} deg, corner {e['corner_gap_min_in']:+.2f} in)")
    if not e["tilt_ok"]:
        out.append(f"tilt change {e['tilt_change_deg']:.1f} deg")
    return out


def q(xs, p):
    xs = sorted(xs)
    return xs[int(round(p * (len(xs) - 1)))]


def yes(b) -> str:
    return "yes" if b else "NO"


def table(path: Path) -> list[str]:
    d = json.loads(path.read_text())
    v, pn, k = d["verdict"], d["pass_numbers"], d.get("repeats", 1)
    rows = d["rows"]
    rand = [e for e in rows if e["kind"] == "random"]
    cfg = json.dumps(d["servo_cfg"])
    rule = f", teacher rule `{d.get('teacher_rule', 'sn3')}`" if d["servo"] != "posture" else " (no teacher: q(h_lim))"
    lines = [f"### `{d['servo']}` servo ({cfg}){rule}, {d['num_envs']} envs, "
             f"seed {d['seed']}" + (f", centre / mount / corners × {k}" if k > 1 else ""), "",
             "| pass number | result | pass |", "|---|---|---|",
             f"| G2: rise within ±{pn['G2_in']:g} in on ≥ {pn['G2_share']:.0%} of the random draws | "
             f"{v['G2']['share_within_1in']:.1%} of {v['G2']['n']} | {yes(v['G2']['pass'])} |",
             f"| G3: a leg unloaded ≥ {pn['G3_s']:g} s after lift-off on ≤ {pn['G3_share']:.0%} of the random draws | "
             f"{v['G3']['share_unloaded_ge_0p5s_after_liftoff']:.1%} of {v['G3']['n']} (counted from touchdown, as "
             f"sn3 did, not a gate: {v['G3']['not_a_gate_share_from_touchdown']:.1%}) | {yes(v['G3']['pass'])} |",
             f"| six legs loaded at the top (≥ {pn['unloaded_frac']:.0%} of share over the last "
             f"{pn['six_loaded_top_window_s']:g} s), held to G3's {pn['G3_share']:.0%} | "
             f"{v['six_loaded_top']['share_not_six_loaded']:.1%} of {v['six_loaded_top']['n']} not | "
             f"{yes(v['six_loaded_top']['pass'])} |",
             f"| G4: no fall on any env | {v['G4']['falls']} of {v['G4']['n']} | {yes(v['G4']['pass'])} |",
             f"| tilt change ≤ {pn['tilt_change_deg']:g}° on the centre draw" + ("s" if k > 1 else "") + " | "
             + (f"{min(v['tilt_centre']['tilt_change_deg']):.1f}-{max(v['tilt_centre']['tilt_change_deg']):.1f}° "
                f"({sum(x > pn['tilt_change_deg'] for x in v['tilt_centre']['tilt_change_deg'])} of {k} over)"
                if k > 1 else f"{v['tilt_centre']['tilt_change_deg'][0]:.1f}°")
             + f" | {yes(v['tilt_centre']['pass'])} |", ""]
    lines += ["Random draws (p10 / p50 / p90 / worst):", ""]
    for key, name in (("rise_err_in", "rise error [in]"), ("longest_unloaded_after_liftoff_s", "longest unloaded leg after "
                      "lift-off [s]"), ("tilt_change_deg", "tilt change [deg]"),
                      ("worst_abs_roll_pitch_deg", "worst |roll|,|pitch| [deg]"), ("lift_off_s", "belly lift-off [s]")):
        xs = [e[key] for e in rand if e[key] is not None]
        worst = min(xs) if key == "rise_err_in" and abs(min(xs)) > abs(max(xs)) else max(xs)
        lines.append(f"- {name}: {q(xs, .1):.2f} / {q(xs, .5):.2f} / {q(xs, .9):.2f} / {worst:.2f}"
                     + (f" ({sum(1 for e in rand if e[key] is None)} never lifted off)" if key == "lift_off_s" else ""))
    never = defaultdict(int)
    for e in rand:
        for leg, t in enumerate(e.get("t_touchdown_s") or []):
            if t is None:
                never[leg] += 1
    if never:
        lines.append(f"- legs that never touched down (random draws, by leg 0-5 = FL FR ML MR RL RR): {dict(never)}")
    for kind, name in (("centre", "centre"), ("mount", "measured mount")):
        es = [e for e in rows if e["kind"] == kind]
        bad = [m for m in (misses(e) for e in es) if m]
        e0 = es[0]
        lines.append(f"- {name}" + (f" ({len(es)} copies, {len(bad)} miss something)" if len(es) > 1 else "")
                     + f": rise {e0['rise_err_in']:+.2f} in, longest unloaded after lift-off "
                     f"{e0['longest_unloaded_after_liftoff_s']:.2f} s, tilt change {e0['tilt_change_deg']:.1f}°, "
                     f"lift-off {'never' if e0['lift_off_s'] is None else format(e0['lift_off_s'], '.2f') + ' s'}; "
                     + ("passes every pass number" if not misses(e0) else "misses: " + "; ".join(misses(e0))))
        if len(es) > 1:
            tl = [e["tilt_change_deg"] for e in es]
            re = [e["rise_err_in"] for e in es]
            lines.append(f"  - over its copies: rise {min(re):+.2f} to {max(re):+.2f} in, tilt {min(tl):.1f}-{max(tl):.1f}°")
    corners = defaultdict(list)
    for e in rows:
        if e["kind"] == "corner":
            corners[(e["band"], e["end"])].append(e)
    bad = []
    for key, es in corners.items():
        ms = [misses(e) for e in es]
        n_bad = sum(1 for m in ms if m)
        if n_bad:
            worst = max(ms, key=len)
            bad.append((key, es[0]["value"], n_bad, len(es), worst))
    lines += ["", f"Corners (the centre with one band at an end): {len(corners)}, {len(corners) - len(bad)} pass every "
              "pass number" + (" in every copy" if k > 1 else "") + f", {len(bad)} miss one or more"
              + (" in at least one copy" if k > 1 else "") + " (tilt is a pass number only on the centre; shown here "
              "as information):", ""]
    if bad:
        lines += ["| band | end | value | copies missing | misses (one copy) |", "|---|---|---|---|---|"]
        for (band, end), val, n_bad, n, worst in bad:
            lines.append(f"| {band} | {end} | {val:.4g} | {n_bad} of {n} | {'; '.join(worst)} |")
    return lines + [""]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("checks", nargs="+")
    ap.add_argument("--out", default=None)
    a = ap.parse_args(argv)
    lines = ["# P6a2 PR D: the table-rise check", "",
             "Generated by `scripts/check_table.py` from `check_rise.py`'s output (do not edit by hand).", ""]
    for p in a.checks:
        lines += table(Path(p))
    text = "\n".join(lines)
    if a.out:
        Path(a.out).write_text(text)
        print(f"wrote {a.out}")
    else:
        print(text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
