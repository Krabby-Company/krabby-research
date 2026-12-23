"""P6a2 PR D: the table-rise check's verdict (``experiments/2026-12-18_p6a2_servos_check/scripts/check_gates.py``):
sn3's numbers, with G3 counted after lift-off plus six legs loaded at the top (Nick 12-18, after PR #52's review), and
G4's belly corners measured from the start (Nick 12-20, P6b PR 1). P6c PR 1: the robots that never lift, and Nick's bar."""
from __future__ import annotations

import importlib.util
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
GATES_PY = (REPO / "parkour/parkour_tasks/parkour_tasks/crab_hex_omni_task/experiments/2026-12-18_p6a2_servos_check"
            / "scripts/check_gates.py")
_spec = importlib.util.spec_from_file_location("check_gates__test", GATES_PY)
g = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(g)


def _env(i=0, **kw):
    e = {"env": i, "kind": "random", "rise_err_in": -0.3, "longest_unloaded_s": 0.0,
         "longest_unloaded_after_liftoff_s": 0.0, "top_load_frac_min": [0.9] * 6, "worst_abs_roll_pitch_deg": 3.0,
         "corner_gap_min_in": -0.1, "corner_gap_start_in": [0.0] * 4, "corner_gap_min_per_corner_in": [-0.1] * 4,
         "tilt_change_deg": 2.0, "lift_off_s": 1.5, "t_touchdown_s": [0.0, 0.0, 0.2, 0.0, 0.4, 0.0]}
    e.update(kw)
    e.update(g.env_flags(e))
    return e


def test_g2_needs_nine_random_draws_in_ten_within_an_inch_of_the_drawn_rise():
    """Too short and too far both count, exactly 1 in is within, and a centre draw doesn't count either way."""
    assert [_env(rise_err_in=x)["G2_ok"] for x in (-1.01, -1.0, 1.0, 1.01)] == [False, True, True, False]
    centre = [_env(100, kind="centre", rise_err_in=-5.0)]
    for bad, ok in ((10, True), (11, False)):
        rand = [_env(i, rise_err_in=-1.01 if i < bad else -0.3) for i in range(100)]
        g2 = g.verdict(rand, rand + centre, centre)["G2"]
        assert (g2["share_within_1in"], g2["pass"]) == (1 - bad / 100, ok)


def test_g3_counts_only_after_lift_off():
    """A leg unloaded 2.7 s before the belly leaves the table (the start artefact the review found) passes G3; the
    figure counted from touchdown, as sn3 did, is kept beside it."""
    e = _env(longest_unloaded_s=2.7, longest_unloaded_after_liftoff_s=0.0)
    assert not e["G3_unloaded"] and e["G3_unloaded_from_touchdown"]
    assert _env(longest_unloaded_after_liftoff_s=0.5)["G3_unloaded"]


def test_a_robot_that_never_lifts_cant_pass_and_isnt_an_unloaded_leg():
    """P6c PR 1 (Nick 12-22): a robot whose belly never leaves the table misses the height check whatever its height
    reads, and is not an unloaded leg too; a leg that never touches down on a robot that lifted is one."""
    down = _env(lift_off_s=None, rise_err_in=0.0, t_touchdown_s=[None] * 6)
    assert down["never_lifted"] and not down["G2_ok"] and not down["G3_unloaded"] and not down["never_touched"]
    up = _env(t_touchdown_s=[0.0] * 5 + [None])
    assert up["G2_ok"] and up["never_touched"] and up["G3_unloaded"] and not up["never_lifted"]
    v = g.verdict([_env(), down, up], [], [])
    assert v["G2"]["never_lifted"] == 1 and v["G3"]["never_touched"] == 1
    # in Nick's bar: 25 on the table of 256 pass (231 >= 230.4), 26 fail; none of them is an unloaded leg
    rows = lambda n: [down] * n + [_env()] * (256 - n)  # noqa: E731
    assert g.bar(_seeds(rows(25), rows(25), rows(25)))["pass"]
    assert not g.bar(_seeds(rows(25), rows(26), rows(25)))["pass"]
    assert g.bar({1: rows(25)})["seeds"][1] == {"n": 256, "lifted_within_1in": 231, "never_lifted": 25, "unloaded": 0,
                                                "never_touched": 0, "pass": True}


def _seeds(*rows):
    """The bar's three seeds, each with these random rows and the corner, centre and mount rows of a whole run."""
    rest = [_env(256 + i, kind=k) for i, k in enumerate(["corner"] * 696 + ["centre"] * 4 + ["mount"] * 4)]
    return {seed: rand + rest for seed, rand in zip(g.BAR_SEEDS, rows, strict=True)}


def test_nicks_bar_on_falls_and_unloaded_legs_and_only_on_whole_runs():
    """P6c PR 1 (Nick 12-22): 9 falls over the three seeds pass and 10 fail; one robot past 15 deg fails, and so does one
    whose tilt isn't a number; 9 unloaded legs in a seed pass and 10 fail. Rows short of the bar's own get no answer,
    a missing corner row among them (P6c PR 2): it could have fallen."""
    ok = [_env() for _ in range(256)]
    drop = {"corner_gap_min_per_corner_in": [-0.6, 0.0, 0.0, 0.0]}
    dropped = _env(**drop)
    hanging = _env(longest_unloaded_after_liftoff_s=0.5)
    assert g.bar(_seeds(ok[4:] + [dropped] * 4, ok[5:] + [dropped] * 5, ok))["pass"]
    assert not g.bar(_seeds(ok[5:] + [dropped] * 5, ok[5:] + [dropped] * 5, ok))["pass"]
    corners = _seeds(ok, ok, ok)
    corners[4243][256:266] = [_env(kind="corner", **drop)] * 10
    assert g.bar(corners)["falls_by_kind"]["corner"] == 10 and g.bar(corners)["pass"] is False
    for tilt in (15.1, float("nan")):
        b = g.bar(_seeds(ok[1:] + [_env(worst_abs_roll_pitch_deg=tilt)], ok, ok))
        assert (b["falls"], b["past_15deg"], b["pass"]) == (1, 1, False)
    assert g.bar(_seeds(ok[9:] + [hanging] * 9, ok, ok))["pass"]
    assert not g.bar(_seeds(ok[10:] + [hanging] * 10, ok, ok))["pass"]
    whole = _seeds(ok, ok, ok)
    assert g.bar(whole)["pass"]
    for short in ({}, {4242: whole[4242]}, _seeds(ok, ok, ok[1:]), dict.fromkeys(g.BAR_SEEDS, ok),
                  {**whole, 4244: whole[4244][:300] + whole[4244][301:]}):
        assert g.bar(short)["pass"] is None


def test_six_loaded_at_the_top_sees_a_leg_that_never_touched():
    """Any leg under 5 % of its share in the last 1 s, whatever G3 counted."""
    e = _env(top_load_frac_min=[0.9, 0.9, 0.9, 0.0, 0.9, 0.9])
    assert not e["six_loaded_top"] and not e["G3_unloaded"]
    assert _env(top_load_frac_min=[0.05] * 6)["six_loaded_top"]


def test_the_verdict_holds_six_loaded_to_g3s_share_and_tilt_to_every_centre_copy():
    rand = [_env(i) for i in range(98)] + [_env(98, top_load_frac_min=[0.0] * 6),
                                           _env(99, longest_unloaded_after_liftoff_s=1.0)]
    cen = [_env(100, kind="centre"), _env(101, kind="centre", tilt_change_deg=4.2)]
    v = g.verdict(rand, rand + cen, cen)
    assert v["G2"]["pass"] and v["G3"]["share_unloaded_ge_0p5s_after_liftoff"] == 0.01 and v["G3"]["pass"]
    assert v["six_loaded_top"]["share_not_six_loaded"] == 0.01 and v["six_loaded_top"]["pass"]
    assert not v["tilt_centre"]["pass"]                                  # one centre copy over 4 deg fails it
    rand[0] = _env(0, top_load_frac_min=[0.0] * 6)
    rand[1] = _env(1, top_load_frac_min=[0.0] * 6)
    assert not g.verdict(rand, rand, cen[:1])["six_loaded_top"]["pass"]  # 3 % > 2 %
    assert g.verdict([], [], []) is None


def _corners(start, low, tilt=3.0):
    return _env(corner_gap_start_in=start, corner_gap_min_per_corner_in=low, corner_gap_min_in=min(low),
                worst_abs_roll_pitch_deg=tilt)["G4_fell"]


def test_g4_measures_a_belly_corner_from_where_it_started():
    """P6b PR 1 (Nick 12-20): a corner that starts in the table plane (the first toe to touch props the other side)
    falls only once it drops more than 0.5 in below its start; one that starts above it, past -0.5 in as before;
    exactly 0.5 in is no fall; past 15 deg of roll or pitch falls whatever the corners do."""
    assert not _corners([-0.7, 0.2, 0.3, 0.4], [-0.7, 0.2, 0.3, 0.4])            # starts at -0.7 and stays there
    assert _corners([-0.2, 0.2, 0.3, 0.4], [-0.8, 0.2, 0.3, 0.4])                # -0.2 -> -0.8: drops 0.6
    assert not _corners([-0.25, 0.2, 0.3, 0.4], [-0.75, 0.2, 0.3, 0.4])          # drops exactly 0.5
    assert _corners([-0.25, 0.2, 0.3, 0.4], [-0.7501, 0.2, 0.3, 0.4])
    assert not _corners([0.0, 0.5, 0.5, 0.5], [-0.5, 0.5, 0.5, 0.5])             # from above the plane: -0.5 is none
    assert _corners([0.3, 0.5, 0.5, 0.5], [-0.51, 0.5, 0.5, 0.5])                # ... -0.51 is
    assert _corners([-0.7, 0.2, 0.3, 0.4], [-0.7, -0.6, 0.3, 0.4])               # a low start excuses only its own corner
    assert not _corners([1.0, 0.5, 0.5, 0.5], [0.3, 0.5, 0.5, 0.5])              # drops 0.7 but stays above the plane
    assert _corners([-0.7, 0.2, 0.3, 0.4], [-0.7, 0.2, 0.3, 0.4], tilt=15.1)     # past 15 deg
    assert not _corners([-0.7, 0.2, 0.3, 0.4], [-0.7, 0.2, 0.3, 0.4], tilt=15.0)
