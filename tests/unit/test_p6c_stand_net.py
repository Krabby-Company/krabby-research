"""P6c PR 2: the stand network's checkpoint (``experiments/2026-12-22_p6c_stand_net/scripts/stand_net.py``)."""
from __future__ import annotations

import copy
import importlib.util
from pathlib import Path

import pytest
import torch

REPO = Path(__file__).resolve().parents[2]
STAND_NET_PY = (REPO / "parkour/parkour_tasks/parkour_tasks/crab_hex_omni_task/experiments/2026-12-22_p6c_stand_net"
                / "scripts/stand_net.py")
_spec = importlib.util.spec_from_file_location("stand_net__test", STAND_NET_PY)
sn = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(sn)

CONFIG = {"contract_version": 2, "action_mode": "duty", "label_gain": 35.0, "label_unwind_s": None,
          "outputs": ["FL_hip", "FL_knee"],
          "bands": {"law": {"hip": {"v_max": (0.125, 0.1, 0.2)}}, "slop": {"KV": "2300:25000:1.5"}, "coarse_mm": 45.0}}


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
