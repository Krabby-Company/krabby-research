"""STM duty path for ParkourLocomotionToHWMapper."""

from __future__ import annotations

import numpy as np
import pytest
import torch

from compute.parkour.mappers.model_to_hardware import ParkourLocomotionToHWMapper
from compute.parkour.parkour_types import InferenceResponse
from hal.server.robot_definition_krabby_hex import KRABBY_HEX_DEFINITION


def _response(action: np.ndarray | torch.Tensor) -> InferenceResponse:
    if isinstance(action, np.ndarray):
        action = torch.from_numpy(action)
    return InferenceResponse.create_success(action=action, timing_breakdown=[])


class TestModelToHardwareStm:
    @pytest.mark.parametrize("kwargs, raw, want", [
        ({"stm": True}, [2.0, -3.0, 0.5], [1.0, -1.0, 0.5]),
        ({"stm": False}, [2.0, -3.0, 0.5], [2.0, -3.0, 0.5]),
        ({}, [5.0], [5.0]),
    ], ids=["stm clamps to unit duty", "non-stm passes through", "stm defaults to off"])
    def test_only_stm_clamps_actions_to_unit_duty(self, kwargs, raw, want):
        action = np.array(raw + [0.0] * (18 - len(raw)), dtype=np.float32)
        mapper = ParkourLocomotionToHWMapper(KRABBY_HEX_DEFINITION, **kwargs)
        d = mapper.map(_response(action), observation_timestamp_ns=0).to_positions_dict()
        names = KRABBY_HEX_DEFINITION.get_joint_names()
        assert [d[n] for n in names[: len(want)]] == pytest.approx(want)
