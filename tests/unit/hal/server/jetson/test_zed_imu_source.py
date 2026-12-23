"""P2b: the ZED's IMU read apart from its pictures: units, repeats, errors, and the wall clock."""

from __future__ import annotations

import math
from types import SimpleNamespace

import pytest

from firmware.stm.imu_source import SensorError
from hal.server.jetson.zed_imu_source import ZedImuSensor


class _Zed:
    """The parts of ``ZedCamera`` and pyzed the sensor uses, on a fake pair of clocks."""

    def __init__(self):
        self.mono, self.wall_ns, self.stamp_ns, self.status = 50.0, 1_700_000_000_000_000_000, 0, "SUCCESS"
        self._zed_module = SimpleNamespace(
            SensorsData=lambda: SimpleNamespace(get_imu_data=lambda: self),
            TIME_REFERENCE=SimpleNamespace(CURRENT="CURRENT", IMAGE="IMAGE"),
            ERROR_CODE=SimpleNamespace(SUCCESS="SUCCESS"),
        )
        self.camera = self
        self.timestamp = SimpleNamespace(get_nanoseconds=lambda: self.stamp_ns)

    def get_sensors_data(self, _data, reference):
        assert reference == "CURRENT"
        return self.status

    def get_angular_velocity(self, _out):  # required: pyzed's default list is shared between threads
        return [90.0, 0.0, -180.0]

    def get_linear_acceleration(self, _out):
        return [0.0, 9.8, 0.0]


def test_a_reading_is_stamped_on_the_monotonic_clock_even_when_the_wall_clock_jumps():
    zed = _Zed()
    sensor = ZedImuSensor(zed, clock=lambda: zed.mono, wall_ns=lambda: zed.wall_ns)
    zed.stamp_ns = zed.wall_ns - 4_000_000
    sample = sensor.read()
    assert sample.t == pytest.approx(49.996, abs=1e-6)
    assert sample.gyro_rad_s == pytest.approx((math.pi / 2, 0.0, -math.pi))
    assert sample.accel_m_s2 == (0.0, 9.8, 0.0)
    assert sensor.read() is None  # the same stamp is not a new reading

    zed.mono += 0.01
    zed.wall_ns += 3 * 86_400 * 10**9  # the clock syncs, days ahead
    zed.stamp_ns = zed.wall_ns - 4_000_000
    assert sensor.read().t == pytest.approx(50.006, abs=1e-6)

    zed.status = "SENSORS_NOT_AVAILABLE"
    with pytest.raises(SensorError, match="SENSORS_NOT_AVAILABLE"):
        sensor.read()
