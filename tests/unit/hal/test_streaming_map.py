"""Tests for ``hal.server.streaming_map``."""

from __future__ import annotations

import pytest

from hal.server.isaac.sensor_backend_isaac import IsaacSensorInterface
from hal.server.streaming_map import sensor_by_id

from tests.unit.hal.isaac_sensor_fixtures import ISAAC_CONFIGURED_SENSORS_FIXTURE


@pytest.fixture()
def isaac_iface() -> IsaacSensorInterface:
    return IsaacSensorInterface(configured_sensors=ISAAC_CONFIGURED_SENSORS_FIXTURE)


def test_sensor_by_id(isaac_iface: IsaacSensorInterface) -> None:
    s = sensor_by_id(isaac_iface, "front_rgbd")
    assert s.id == "front_rgbd"


def test_sensor_by_id_missing(isaac_iface: IsaacSensorInterface) -> None:
    with pytest.raises(KeyError, match="not in list_sensors"):
        sensor_by_id(isaac_iface, "does_not_exist")
