"""The exported stand networks' golden check (P6c's ``experiments/2026-12-22_p6c_stand_net/export``, gate G4's desk half, and
``2026-12-27_p6c_knee_range/export``, tuned for knees with a restricted range): each passes as shipped, the check fails when the
board signals are wrong, and each contract refuses a robot outside its trained ranges."""

import copy
import importlib.util
from pathlib import Path

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("onnxruntime")
pytest.importorskip("can")

EXPERIMENTS = Path(__file__).resolve().parents[2] / "parkour/parkour_tasks/parkour_tasks/crab_hex_omni_task/experiments"
EXPORT, KNEE_RANGE = EXPERIMENTS / "2026-12-22_p6c_stand_net/export", EXPERIMENTS / "2026-12-27_p6c_knee_range/export"
_spec = importlib.util.spec_from_file_location("p6c_check_export", EXPORT / "check_export.py")
check = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(check)
CONTRACT = check.oc.load_contract(EXPORT / "contract.json")


@pytest.mark.parametrize("export", [EXPORT, KNEE_RANGE], ids=["p6c", "knee_range"])
def test_the_shipped_export_passes_its_golden_check(export):
    assert check.main(export) == 0


def test_two_legs_swapped_fail_the_golden_check():
    rec = dict(check.load_goldens()["plain"])
    rec["board"] = rec["board"][:, [1, 0, 2, 3, 4, 5]]
    assert not check.replay(CONTRACT, check.load_network(), rec)["pass"]


@pytest.mark.parametrize("export, leg, letter, key, slot, side", [
    (EXPORT, "1", "H", "pot_hi", "hip.pot_hi", "hi"), (EXPORT, "4", "K", "limit_lo", "knee.limit_lo", "lo"),
    (EXPORT, "6", "Y", "period", "yaw.period", "hi"), (KNEE_RANGE, "2", "K", "limit_lo", "knee.limit_lo", "hi"),
    (KNEE_RANGE, "2", "K", "limit_hi", "knee.limit_hi", "lo")])
def test_the_contract_accepts_a_simulated_robot_and_refuses_one_past_a_trained_range(export, leg, letter, key, slot, side):
    contract = check.oc.load_contract(export / "contract.json")
    calibration = check.load_goldens(export / "goldens.npz")["plain"]["calibration"]
    check.oc.ContractBuilder(contract, calibration)
    calibration = copy.deepcopy(calibration)
    end = contract["trained_ranges"][slot][side]
    calibration["joints"][leg][letter][key] = end + (0.01 if side == "hi" else -0.01)
    with pytest.raises(check.oc.ContractRefused, match=slot):
        check.oc.ContractBuilder(contract, calibration)


@pytest.mark.parametrize("travel", [1497, 1545], ids=["by_the_rod", "assumed"])
def test_the_restricted_knees_contract_accepts_the_front_rights_limits(travel):
    """Its board's limits are 999 and 49 counts from its curled end; the contract counts from the uncurled end, a travel away."""
    contract = check.oc.load_contract(KNEE_RANGE / "contract.json")
    calibration = copy.deepcopy(check.load_goldens(KNEE_RANGE / "goldens.npz")["plain"]["calibration"])
    calibration["joints"]["2"]["K"].update(home_count=-travel, limit_lo=-999, limit_hi=-49)
    check.oc.ContractBuilder(contract, calibration)
