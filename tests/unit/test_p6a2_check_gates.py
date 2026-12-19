"""P6a2 PR D: the table-rise check's pass numbers (``experiments/2026-12-18_p6a2_servos_check/scripts/check_gates.py``):
sn3's numbers, with G3 counted after lift-off plus six legs loaded at the top (Nick 12-18, after PR #52's review)."""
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
         "corner_gap_min_in": -0.1, "tilt_change_deg": 2.0}
    e.update(kw)
    e.update(g.env_flags(e))
    return e


def test_the_pass_numbers_are_sn3s():
    assert (g.G2_IN, g.G2_SHARE, g.G3_S, g.G3_SHARE, g.UNLOADED_FRAC) == (1.0, 0.9, 0.5, 0.02, 0.05)
    assert (g.G4_DEG, g.G4_GAP_IN, g.TILT_DEG, g.TOP_WINDOW_S) == (15.0, -0.5, 4.0, 1.0)


def test_g3_counts_only_after_lift_off():
    """A leg unloaded 2.7 s before the belly leaves the table (the start artefact the review found) passes G3; the
    figure counted from touchdown, as sn3 did, is kept beside it."""
    e = _env(longest_unloaded_s=2.7, longest_unloaded_after_liftoff_s=0.0)
    assert not e["G3_unloaded"] and e["G3_unloaded_from_touchdown"]
    assert _env(longest_unloaded_after_liftoff_s=0.5)["G3_unloaded"]


def test_six_loaded_at_the_top_sees_a_leg_that_never_touched():
    """G3 can't see a leg that never touches down; six-loaded can: any leg under 5 % of its share in the last 1 s."""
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
