"""P6c PR 2: the stand network's checkpoint (``experiments/2026-12-22_p6c_stand_net/scripts/stand_net.py``), and the
fine-tune's edit of it (12-27)."""
from __future__ import annotations

import copy
import importlib.util
import json
from pathlib import Path

import pytest
import torch

REPO = Path(__file__).resolve().parents[2]
STAND_NET_PY = (REPO / "parkour/parkour_tasks/parkour_tasks/crab_hex_omni_task/experiments/2026-12-22_p6c_stand_net"
                / "scripts/stand_net.py")


def _load(name):
    spec = importlib.util.spec_from_file_location(f"{name}__test", STAND_NET_PY.with_name(f"{name}.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


sn, train = _load("stand_net"), _load("train")
CONTRACT = json.loads((REPO / "firmware/stm/obs_contract.json").read_text())

CONFIG = {"contract_version": 2, "action_mode": "duty", "label_gain": 35.0, "label_unwind_s": None,
          "outputs": ["FL_hip", "FL_knee"],
          "bands": {"law": {"hip": {"v_max": (0.125, 0.1, 0.2)},
                            "knee": {"i_idle": (0.3, 0.15, 0.9), "f_hold": (4500.0, 2250.0, 4500.0), "k_f": (165.0, 130.0, 210.0)}},
                    "contract": {"knee_hall.home_error_mm": [0.0, -0.5, 0.5], "knee_hall.limit_lo_inset_mm": [10.0, 5.0, 20.0]},
                    "slop": {"KV": "2300:25000:1.5"}, "coarse_mm": 45.0}}


@pytest.mark.parametrize("path, value", [
    (("contract_version",), 3), (("action_mode",), "position"), (("label_gain",), 20.0),
    (("label_unwind_s",), 2.0),
    (("bands", "law", "hip", "v_max"), (0.125, 0.1, 0.3)), (("outputs",), ["FL_knee", "FL_hip"])])
def test_a_checkpoint_loads_the_same_network_and_is_refused_by_a_run_that_differs(tmp_path, path, value):
    net = sn.StandNet().eval()
    net.mean += 0.5
    net.spread *= 2.0
    sn.save(tmp_path / "m.pt", net, CONFIG, round=3)
    obs = torch.randn((8, sn.N_OBS))
    same, ck = sn.load(tmp_path / "m.pt", copy.deepcopy(CONFIG))
    assert ck["round"] == 3 and torch.equal(same(obs), net(obs))
    other = copy.deepcopy(CONFIG)
    at = other
    for key in path[:-1]:
        at = at[key]
    at[path[-1]] = value
    with pytest.raises(ValueError, match=r"doesn't match this run: its " + r"\.".join(path)):
        sn.load(tmp_path / "m.pt", other)


def test_a_checkpoint_from_before_a_band_changed_loads_only_when_asked_and_only_past_that_band(tmp_path):
    sn.save(tmp_path / "m.pt", sn.StandNet(), CONFIG)
    wider = copy.deepcopy(CONFIG)
    wider["bands"]["law"]["knee"].update(i_idle=(0.3, 0.15, 3.3), f_hold=(800.0, 400.0, 4500.0))
    wider["bands"]["contract"] = {"knee_hall.home_error_mm": [0.0, -10.0, 10.0],
                                  "knee_hall.limit_lo_inset_mm": [10.0, 5.0, 66.0, "uniform"]}
    sn.load(tmp_path / "m.pt", wider, knee_bands_before_12_27=True)
    with pytest.raises(ValueError, match="knee_hall"):
        sn.load(tmp_path / "m.pt", wider)
    wider["bands"]["law"]["knee"]["k_f"] = (165.0, 130.0, 300.0)
    with pytest.raises(ValueError, match=r"bands\.law\.knee\.k_f"):
        sn.load(tmp_path / "m.pt", wider, knee_bands_before_12_27=True)
    play = copy.deepcopy(CONFIG)                                            # the hip pot's play since 12-28: its own option
    play["bands"]["contract"]["hip_pot.play_mm"] = [5.0, 0.0, 8.0]
    sn.load(tmp_path / "m.pt", play, hip_play_before_12_28=True)
    with pytest.raises(ValueError, match=r"hip_pot\.play_mm"):
        sn.load(tmp_path / "m.pt", play, knee_bands_before_12_27=True)


def test_the_switched_off_inputs_never_reach_the_duties_before_or_after_training(monkeypatch):
    torch.manual_seed(0)
    net = sn.StandNet().eval()
    off = sn.switch_off(net, CONTRACT)
    # 24 limits now; each of the 18 flags now and in the 10 ticks before (none is in the memory)
    assert len(off) == 24 + 18 * 11
    obs = torch.randn((64, sn.N_OBS))
    moved = obs.clone()
    moved[:, off] = 1000.0
    assert torch.equal(net(obs), net(moved))
    before = net(obs)
    monkeypatch.setattr(train, "BUFFER_ROWS", 64)
    monkeypatch.setattr(train, "BATCH", 64)
    buf = train.Buffer(torch, sn.N_OBS, 0)
    buf.add(obs, torch.rand((64, 12)), torch.arange(64) % 4)
    train.learn(torch, net, torch.optim.Adam(net.parameters(), lr=1e-3), buf, 3, 0, 10, "cpu")
    assert not torch.equal(net(obs), before) and torch.equal(net(obs), net(moved))
