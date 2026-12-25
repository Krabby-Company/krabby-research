"""The exported stand network's golden check (``experiments/2026-12-22_p6c_stand_net/export``, gate G4's desk half): it
passes as shipped, it fails when the board signals are wrong, and its contract refuses a robot outside the trained ranges."""

import copy
import importlib.util
from pathlib import Path

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("onnxruntime")
pytest.importorskip("can")

EXPORT = (Path(__file__).resolve().parents[2] / "parkour/parkour_tasks/parkour_tasks/crab_hex_omni_task/experiments"
          / "2026-12-22_p6c_stand_net/export")
_spec = importlib.util.spec_from_file_location("p6c_check_export", EXPORT / "check_export.py")
check = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(check)
CONTRACT = check.oc.load_contract(EXPORT / "contract.json")


def test_the_shipped_export_passes_its_golden_check():
    assert check.main() == 0


def test_two_legs_swapped_fail_the_golden_check():
    rec = dict(check.load_goldens()["plain"])
    rec["board"] = rec["board"][:, [1, 0, 2, 3, 4, 5]]
    assert not check.replay(CONTRACT, check.load_network(), rec)["pass"]


@pytest.mark.parametrize("leg, letter, key, slot, side", [
    ("1", "H", "pot_hi", "hip.pot_hi", "hi"), ("4", "K", "limit_lo", "knee.limit_lo", "lo"),
    ("6", "Y", "period", "yaw.period", "hi")])
def test_the_contract_accepts_a_simulated_robot_and_refuses_one_past_a_trained_range(leg, letter, key, slot, side):
    calibration = check.load_goldens()["plain"]["calibration"]
    check.oc.ContractBuilder(CONTRACT, calibration)
    calibration = copy.deepcopy(calibration)
    end = CONTRACT["trained_ranges"][slot][side]
    calibration["joints"][leg][letter][key] = end + (0.01 if side == "hi" else -0.01)
    with pytest.raises(check.oc.ContractRefused, match=slot):
        check.oc.ContractBuilder(CONTRACT, calibration)
