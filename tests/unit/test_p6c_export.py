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
    (EXPORT, "1", "H", "limit_hi", "hip.limit_hi", "hi"), (EXPORT, "4", "K", "limit_lo", "knee.limit_lo", "lo"),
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


H2, H3 = (3, 427), (11, 626)  # two of the robot's hips: counts fully in and fully out (P3a's hip pot investigation, 12-28)


def _inside(ends, lo_mm=30.0, hi_mm=190.0):
    """Travel limits at these mm from fully in, as counts of a pot with ``ends``."""
    return tuple(round(ends[0] + (ends[1] - ends[0]) * mm / 200.0) for mm in (lo_mm, hi_mm))


@pytest.mark.parametrize("ends, limits, refusal", [
    (H2, _inside(H2), None), (H3, _inside(H3), None), ((0, 400), _inside((0, 400)), None), ((20, 670), _inside((20, 670)), None),
    (H3, _inside(H2), "hip.limit_hi"), (H2, _inside(H3), "hip.limit_hi"),                        # the other model's ends
    ((3, 402), _inside((3, 402)), "hip pot ends"), ((3, 654), _inside((3, 654)), "hip pot ends"),    # 399 and 651 counts
    ((21, 621), _inside((21, 621)), "hip pot ends"),
    (H2, (67, 427), "isn't inside"),                                                             # a limit at its own end
    (H2, (55, 406), "hip.limit_lo"), (H2, (98, 406), "hip.limit_lo"), (H2, (67, 368), "hip.limit_hi")])  # 24.5, 44.8, 172.2 mm
def test_the_current_export_judges_a_hip_in_mm_between_its_own_ends(ends, limits, refusal):
    contract = check.oc.load_contract(KNEE_RANGE / "contract.json")
    calibration = copy.deepcopy(check.load_goldens(KNEE_RANGE / "goldens.npz")["plain"]["calibration"])
    calibration["joints"]["1"]["H"].update(pot_lo=ends[0], pot_hi=ends[1], limit_lo=limits[0], limit_hi=limits[1])
    if refusal is None:
        check.oc.ContractBuilder(contract, calibration)
    else:
        with pytest.raises(check.oc.ContractRefused, match=refusal):
            check.oc.ContractBuilder(contract, calibration)


@pytest.mark.parametrize("travel", [1497, 1545], ids=["by_the_rod", "assumed"])
def test_the_restricted_knees_contract_accepts_the_front_rights_limits(travel):
    """Its board's limits are 999 and 49 counts from its curled end; the contract counts from the uncurled end, a travel away."""
    contract = check.oc.load_contract(KNEE_RANGE / "contract.json")
    calibration = copy.deepcopy(check.load_goldens(KNEE_RANGE / "goldens.npz")["plain"]["calibration"])
    calibration["joints"]["2"]["K"].update(home_count=-travel, limit_lo=-999, limit_hi=-49)
    check.oc.ContractBuilder(contract, calibration)
