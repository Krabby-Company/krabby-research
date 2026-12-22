"""P6a2 PR D: the table-rise check's pass numbers and verdict, apart from Isaac (``check_rise.py`` and
``check_table.py`` load it; ``tests/unit/test_p6a2_check_gates.py`` tests the verdict).

sn3's numbers (Nick 12-18: kept), with G3 as Nick set it on 12-18 after PR #52's review:

* **G2**: the rise (sn3's statistic: the mean belly-corner gap's change from the rise's start to its end) within
  ``G2_IN`` of the drawn rise on at least ``G2_SHARE`` of the random draws.
* **G3**: a leg below ``UNLOADED_FRAC`` of its share of the load for ``G3_S`` or longer, counted **only once the belly
  has left the table** (all four corners 0.1 in clear), on at most ``G3_SHARE`` of the random draws. sn3 counted from
  the leg's touchdown; on this scenario a toe that starts on its pad latches touchdown at the start and the count
  then measured the start (PR #52's review), so that version is kept only as a figure (``g3_from_touchdown``).
* **Six loaded at the top** (beside G3, Nick 12-18): every leg at or above ``UNLOADED_FRAC`` of its share on every
  tick of the powered hold's last ``TOP_WINDOW_S``. G3 cannot see a leg that never touches; this does. Nick set no
  bar of its own: the verdict reports the share that fails and holds it to G3's ``G3_SHARE``.
* **G4**: no env past ``G4_DEG`` of roll or pitch, nor a belly corner that drops more than ``-G4_GAP_IN`` below where
  it started (its gap to the table plane at the rise's first sample, after the start placement has settled) and is
  then more than ``-G4_GAP_IN`` into the table plane. Measured from the start (Nick 12-20, P6b PR 1): on the
  pipeline's ground the first toe to touch props its side of the belly, so a robot can start with a corner up to
  0.76 in into the plane before the servo acts; #54's pads, fitted under the hanging toes, never showed it (its
  lowest start corner was -0.06 in). A corner that starts in the plane falls only past ``start + G4_GAP_IN``; one that
  starts above it, past ``G4_GAP_IN`` as before, so the rule never counts a fall the plane rule would not. P6c scores
  with this gate too.
* **Tilt**: the roll or pitch change from the rise's start at most ``TILT_DEG`` on every centre draw.
"""
from __future__ import annotations

G2_IN, G2_SHARE = 1.0, 0.9
G3_S, G3_SHARE = 0.5, 0.02
UNLOADED_FRAC = 0.05
TOP_WINDOW_S = 1.0
G4_DEG, G4_GAP_IN = 15.0, -0.5
TILT_DEG = 4.0
PASS_NUMBERS = {"G2_in": G2_IN, "G2_share": G2_SHARE, "G3_s": G3_S, "G3_share": G3_SHARE, "unloaded_frac": UNLOADED_FRAC,
                "six_loaded_top_window_s": TOP_WINDOW_S, "G4_deg": G4_DEG, "G4_gap_in": G4_GAP_IN,
                "tilt_change_deg": TILT_DEG, "G3_counts": "after lift-off (Nick 12-18)",
                "G4_corner_from": "the start: min(start gap, 0) + G4_gap_in, per corner (Nick 12-20)"}


def g4_corner_fell(e: dict) -> bool:
    """G4's corner rule: some belly corner's lowest gap (``corner_gap_min_per_corner_in``, in) below
    ``min(its start gap, 0) + G4_GAP_IN`` (``corner_gap_start_in``: the rise's first sample). Exactly 0.5 in is no fall."""
    return any(lo < min(st, 0.0) + G4_GAP_IN
               for lo, st in zip(e["corner_gap_min_per_corner_in"], e["corner_gap_start_in"], strict=True))


def env_flags(e: dict) -> dict:
    """Per-env pass flags from one env's measurements (``check_rise.py``'s row)."""
    return {"G2_ok": abs(e["rise_err_in"]) <= G2_IN,
            "G3_unloaded": e["longest_unloaded_after_liftoff_s"] >= G3_S,
            "G3_unloaded_from_touchdown": e["longest_unloaded_s"] >= G3_S,
            "six_loaded_top": min(e["top_load_frac_min"]) >= UNLOADED_FRAC,
            "G4_fell": e["worst_abs_roll_pitch_deg"] > G4_DEG or g4_corner_fell(e),
            "tilt_ok": e["tilt_change_deg"] <= TILT_DEG}


def verdict(es_rand: list, es_all: list, es_centre: list) -> dict | None:
    """The verdict per pass number: G2, G3 and six-loaded over the random draws, G4 over every env, tilt over every
    centre draw (more than one when the centre is repeated)."""
    n = len(es_rand)
    if n == 0:
        return None
    g2 = sum(e["G2_ok"] for e in es_rand) / n
    g3 = sum(e["G3_unloaded"] for e in es_rand) / n
    g3_td = sum(e["G3_unloaded_from_touchdown"] for e in es_rand) / n
    six = sum(not e["six_loaded_top"] for e in es_rand) / n
    falls = [e["env"] for e in es_all if e["G4_fell"]]
    tilt = [e["tilt_change_deg"] for e in es_centre]
    return {"G2": {"share_within_1in": g2, "pass": g2 >= G2_SHARE, "n": n},
            "G3": {"share_unloaded_ge_0p5s_after_liftoff": g3, "pass": g3 <= G3_SHARE, "n": n,
                   "not_a_gate_share_from_touchdown": g3_td},
            "six_loaded_top": {"share_not_six_loaded": six, "pass": six <= G3_SHARE, "n": n,
                               "bar": "G3's 2 % (Nick set no bar of its own)"},
            "G4": {"falls": len(falls), "fall_envs": falls, "pass": not falls, "n": len(es_all)},
            "tilt_centre": {"tilt_change_deg": tilt, "pass": bool(tilt) and all(x <= TILT_DEG for x in tilt)}}
