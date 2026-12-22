"""Unit tests for the omni per-category reward telemetry's bearing -> category map (pure torch).

Pins ``crab_hex_omni_command_math.telemetry_category`` (stride/posture plan, step 4):

* ``stand`` / ``turn`` / ``move_turn`` come straight from the slot and ignore ``bearing``
  entirely -- slot precedence over any bearing value;
* a ``SLOT_MOVE`` row is bucketed by ``|bearing|``: ``fwd`` <= 22.5 deg, ``side`` in
  [67.5, 112.5] deg, ``back`` >= 157.5 deg, ``diag`` otherwise -- both boundaries inclusive
  to their named bucket, and both signs (left/right, i.e. +-bearing) land in the same bucket;
* an unwrapped bearing (outside [-pi, pi]) is wrapped internally, so a caller that forgets to
  wrap gets the same category as one that did not.
"""

from __future__ import annotations

import importlib.util
import math
from pathlib import Path

import pytest
import torch

TASKS = Path(__file__).resolve().parents[2] / "parkour" / "parkour_tasks" / "parkour_tasks"
COMMAND_MATH_PY = TASKS / "crab_hex_omni_task" / "mdp" / "crab_hex_omni_command_math.py"


def _load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


cm = _load("crab_hex_omni_command_math__telemetry_test", COMMAND_MATH_PY)

CATS = cm.TELEMETRY_CATEGORIES
STAND, FWD, SIDE, BACK, DIAG, TURN, MOVE_TURN = (CATS.index(n) for n in CATS)


def _deg(d: float) -> torch.Tensor:
    return torch.tensor([math.radians(d)])


def _cat(slot: int, bearing_deg: float) -> int:
    out = cm.telemetry_category(torch.tensor([slot], dtype=torch.long), _deg(bearing_deg))
    assert out.dtype == torch.long
    assert out.shape == (1,)
    return int(out.item())


# --------------------------------------------------------------------------------- categories
def test_categories_are_the_seven_named_buckets():
    assert cm.TELEMETRY_CATEGORIES == ("stand", "fwd", "side", "back", "diag", "turn", "move_turn")


#: (slot, bearing in degrees, category). ``stand`` / ``turn`` / ``move_turn`` ignore the bearing; a
#: ``move`` row is bucketed by ``|bearing|`` with both boundaries inclusive to their named bucket and
#: both signs alike; an unwrapped bearing lands where its wrapped twin does.
ROWS = (
    # slot precedence: the slot wins over any bearing
    [("STAND", d, "stand") for d in (0.0, 45.0, 90.0, 135.0, 180.0, -90.0)]
    + [("TURN", d, "turn") for d in (0.0, 45.0, 90.0, 135.0, 180.0, -90.0)]
    + [("MOVE_TURN", d, "move_turn") for d in (0.0, 45.0, 90.0, 135.0, 180.0, -90.0)]
    # boundaries
    + [("MOVE", d, "fwd") for d in (22.5, -22.5, 0.0)]
    + [("MOVE", d, "diag") for d in (22.5 + 1e-3, -(22.5 + 1e-3))]
    + [("MOVE", d, "side") for d in (67.5, 90.0, 112.5, -67.5, -90.0, -112.5)]
    + [("MOVE", d, "diag") for d in (67.5 - 1e-3, 112.5 + 1e-3)]
    + [("MOVE", d, "back") for d in (157.5, -157.5, 180.0, -180.0)]
    + [("MOVE", 157.5 - 1e-3, "diag")]
    + [("MOVE", d, "diag") for d in (45.0, -45.0, 135.0, -135.0)]
    # wrap-around: 200 deg unwrapped == -160 deg wrapped, |bearing| = 160 >= 157.5 -> back
    + [("MOVE", 200.0, "back")]
    + [("MOVE", d, c) for base, c in ((10.0, "fwd"), (90.0, "side"), (170.0, "back"), (45.0, "diag"))
       for d in (base, base + 360.0)]
    + [("MOVE", d, "diag") for d in (30.0, 30.0 - 720.0)]
)


@pytest.mark.parametrize("slot, bearing_deg, cat", ROWS)
def test_category_of_one_row(slot, bearing_deg, cat):
    assert _cat(getattr(cm, f"SLOT_{slot}"), bearing_deg) == CATS.index(cat)


# ------------------------------------------------------------------------------------------ batch
def test_batched_rows_mix_slots_and_bearings_independently():
    slot = torch.tensor(
        [cm.SLOT_STAND, cm.SLOT_MOVE, cm.SLOT_MOVE, cm.SLOT_MOVE, cm.SLOT_MOVE, cm.SLOT_TURN, cm.SLOT_MOVE_TURN],
        dtype=torch.long,
    )
    bearing = torch.deg2rad(torch.tensor([90.0, 0.0, 90.0, -90.0, 180.0, 45.0, 45.0]))
    out = cm.telemetry_category(slot, bearing)
    expected = torch.tensor([STAND, FWD, SIDE, SIDE, BACK, TURN, MOVE_TURN], dtype=torch.long)
    assert torch.equal(out, expected)


def test_output_dtype_and_device_match_slot_id():
    slot = torch.tensor([cm.SLOT_MOVE, cm.SLOT_STAND], dtype=torch.long)
    bearing = torch.zeros(2)
    out = cm.telemetry_category(slot, bearing)
    assert out.dtype == slot.dtype
    assert out.device == slot.device
    assert out.shape == slot.shape


if __name__ == "__main__":
    import sys

    sys.exit(pytest.main([__file__, "-v"]))
