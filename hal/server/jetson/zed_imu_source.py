"""The ZED's IMU, read apart from its pictures (P2b), for ``firmware.stm.imu_source.ImuReader``.

``ZedCamera`` reads the IMU only after a grab, at the picture's time, so a slow or stalled HAL
loop leaves its last reading standing. ``get_sensors_data`` with ``TIME_REFERENCE.CURRENT``
returns the newest reading without a grab, and may be called from another thread than
``grab()`` (Stereolabs' sensor guide).
"""

from __future__ import annotations

import math
import time
from typing import Any, Callable

from firmware.stm.imu_source import RawSample, SensorError


class ZedImuSensor:
    """The newest reading of an open ``ZedCamera``'s IMU, in the SDK's axes."""

    def __init__(
        self,
        camera: Any,
        *,
        clock: Callable[[], float] = time.monotonic,
        wall_ns: Callable[[], int] = time.time_ns,
    ) -> None:
        self._sl = camera._zed_module
        self._camera = camera.camera
        self._data = self._sl.SensorsData()  # its own buffer: the grab path fills the camera's
        self._clock = clock
        self._wall_ns = wall_ns
        self._last_ns: int | None = None

    def read(self) -> RawSample | None:
        status = self._camera.get_sensors_data(self._data, self._sl.TIME_REFERENCE.CURRENT)
        if status != self._sl.ERROR_CODE.SUCCESS:
            raise SensorError(f"get_sensors_data: {status}")
        # The SDK stamps in wall-clock time, which jumps when the Orin's clock syncs after boot,
        # so both clocks are read each time. Monotonic first: a pause between the two then makes
        # the sample look older, never ahead of now.
        mono, wall_ns = self._clock(), self._wall_ns()
        imu = self._data.get_imu_data()
        stamp_ns = int(imu.timestamp.get_nanoseconds())
        if stamp_ns == self._last_ns:
            return None
        self._last_ns = stamp_ns
        # Lists of our own: pyzed's default one is shared with the grab path's thread.
        gx, gy, gz = (math.radians(float(v)) for v in imu.get_angular_velocity([0.0, 0.0, 0.0]))
        ax, ay, az = (float(v) for v in imu.get_linear_acceleration([0.0, 0.0, 0.0]))
        return RawSample(mono - (wall_ns - stamp_ns) * 1e-9, (gx, gy, gz), (ax, ay, az))
