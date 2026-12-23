"""The robot's IMUs (P2b): from a sensor's raw readings to a robot-state slot.

``ImuReader`` runs one sensor on its own thread, so neither a stalled camera nor a pulled cable
can hold up the control loop. It polls about 200 times a second and publishes at 50 Hz into the
CAN SDK's ``ImuSlots``: roll, pitch, body rates and acceleration in the **body frame** (+X front,
+Y left, +Z up; so left side up is positive roll and **nose up is negative pitch**), stamped with
the sensor's own time on the host monotonic clock.

Each published sample is the newest gyro reading, the acceleration averaged over the 20 ms since
the last one, and a complementary filter's roll and pitch: the filter P6's networks are trained
on (``contract_obs.py`` ``_imu_samples``).

The mount file (``imu_mount.json`` beside the calibration file, written by
``firmware.stm.imu_level``) says how each sensor sits: its nominal direction, then the small
correction and the gyro's rest offset the level step measured. It is read when the HAL starts.
A sensor with no nominal direction publishes only its raw readings; one not yet levelled shows
its values. Both stay invalid.

A slot's staleness is judged when it is read (``imu_slots.judge``), so a read that never returns
shows invalid too.
"""

from __future__ import annotations

import json
import logging
import math
import os
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Mapping, Protocol

import numpy as np

from firmware.stm import calibration_file, imu_slots

logger = logging.getLogger(__name__)

GRAVITY = 9.80665
POLL_S = 0.005
PUBLISH_S = 0.02  # 50 Hz, inside both IMUs' trained rates (obs_contract.json)
FILTER_TAU_S = 0.5  # the contract's centre
MAX_SAMPLE_AGE_S = 1.0  # an older stamp is another clock (or a clock that jumped), not a late sample
EVENT_MIN_S = 1.0  # a flapping sensor may not fill the run log's events
STOP_JOIN_S = 1.0

MOUNT_FILE_NAME = "imu_mount.json"
MOUNT_SCHEMA = 1

# The IMU rows' place in the run log's frames.log: not a CAN bus.
LOG_BUS = "imu"

NO_MOUNT = "no mount recorded"
NOT_LEVELLED = "not levelled"


class SensorError(Exception):
    """The sensor couldn't be read."""


@dataclass(frozen=True)
class RawSample:
    """One reading in the sensor's own axes. ``t``: when it was measured, host monotonic s."""

    t: float
    gyro_rad_s: tuple[float, float, float]
    accel_m_s2: tuple[float, float, float]


class ImuSensor(Protocol):
    def read(self) -> RawSample | None:
        """The newest reading, or None if there is no new one since the last call. Raises
        (``SensorError`` or anything else) when the sensor can't be read."""
        ...


# --- the mount -------------------------------------------------------------------------------

DIRECTIONS = {
    "front": (1.0, 0.0, 0.0),
    "back": (-1.0, 0.0, 0.0),
    "left": (0.0, 1.0, 0.0),
    "right": (0.0, -1.0, 0.0),
    "up": (0.0, 0.0, 1.0),
    "down": (0.0, 0.0, -1.0),
}


def nominal_rotation(x: str, z: str, nose_down_deg: float = 0.0) -> np.ndarray:
    """Sensor axes to body axes: which way the sensor's X and Z arrows point on the body, then
    the whole sensor pitched nose down by *nose_down_deg* (a camera that looks at the floor)."""
    ex, ez = np.array(DIRECTIONS[x]), np.array(DIRECTIONS[z])
    if abs(float(ex @ ez)) > 1e-9:
        raise ValueError(f"the X and Z arrows can't point {x} and {z}: they must be at right angles")
    axes = np.column_stack([ex, np.cross(ez, ex), ez])
    c, s = math.cos(math.radians(nose_down_deg)), math.sin(math.radians(nose_down_deg))
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]) @ axes


def rest_accel(roll: float, pitch: float) -> np.ndarray:
    """What an accelerometer in the body frame reads at rest (it points up)."""
    return GRAVITY * np.array(
        [-math.sin(pitch), math.sin(roll) * math.cos(pitch), math.cos(roll) * math.cos(pitch)]
    )


def accel_roll_pitch(accel: np.ndarray) -> tuple[float, float]:
    ax, ay, az = (float(v) for v in accel)
    return math.atan2(ay, az), math.atan2(-ax, math.hypot(ay, az))


def level_correction(nominal: np.ndarray, accel_sensor: np.ndarray, roll: float, pitch: float) -> np.ndarray:
    """The smallest rotation, applied after *nominal*, that makes the sensor's rest acceleration
    read the body's true *roll* and *pitch*. It says nothing about a turn about the vertical."""
    have = nominal @ np.asarray(accel_sensor, dtype=float)
    want = rest_accel(roll, pitch)
    have, want = have / np.linalg.norm(have), want / np.linalg.norm(want)
    k, c = np.cross(have, want), float(have @ want)
    if c < -0.999:
        raise ValueError("the sensor reads upside down against its nominal direction")
    skew = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    return np.eye(3) + skew + skew @ skew / (1.0 + c)


def rotation_angle(rotation: np.ndarray) -> float:
    return math.acos(max(-1.0, min(1.0, (float(np.trace(rotation)) - 1.0) / 2.0)))


@dataclass(frozen=True)
class Mount:
    """How one sensor sits. ``rotation`` (sensor to body) is None with no nominal direction."""

    rotation: np.ndarray | None = None
    gyro_offset: np.ndarray | None = None  # sensor axes, rad/s
    levelled: bool = False

    @property
    def reason(self) -> str | None:
        """Why its values can't be trusted yet, or None."""
        return NO_MOUNT if self.rotation is None else None if self.levelled else NOT_LEVELLED


def _rotation(value: Any, where: str) -> np.ndarray:
    m = np.asarray(value, dtype=float)
    if m.shape != (3, 3) or not np.isfinite(m).all() or not np.allclose(m @ m.T, np.eye(3), atol=1e-6) or np.linalg.det(m) < 0:
        raise ValueError(f"{where} is not a rotation matrix")
    return m


def mount_from_record(record: Mapping[str, Any]) -> Mount:
    """A sensor's record as a ``Mount``; ``ValueError`` if it doesn't check."""
    nominal = _rotation(record["nominal"], "nominal")
    level = record.get("level")
    if level is None:
        return Mount(rotation=nominal)
    offset = np.asarray(level["gyro_offset_rad_s"], dtype=float)
    if offset.shape != (3,) or not np.isfinite(offset).all():
        raise ValueError("gyro_offset_rad_s must be three numbers")
    return Mount(rotation=_rotation(level["correction"], "correction") @ nominal, gyro_offset=offset, levelled=True)


def mount_path(environ: Mapping[str, str] | None = None) -> Path | None:
    """The mount file, beside the calibration file; None when no calibration file is configured."""
    calibration = calibration_file.path_from_env(environ)
    return None if calibration is None else Path(calibration).with_name(MOUNT_FILE_NAME)


def read_mount_document(path: Path) -> dict[str, Any]:
    """The mount file's document (an empty one if there is no file). Raises ``ValueError`` or
    ``OSError`` when it can't be used."""
    try:
        doc = json.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return {"schema": MOUNT_SCHEMA, "sensors": {}}
    if not isinstance(doc, dict) or doc.get("schema") != MOUNT_SCHEMA or not isinstance(doc.get("sensors"), dict):
        raise ValueError(f"{path} is not a schema {MOUNT_SCHEMA} mount file")
    return doc


def load_mount(slot: str, path: Path | None) -> Mount:
    """*slot*'s mount. Never raises: a file or record that can't be used is no mount."""
    if path is None:
        return Mount()
    try:
        record = read_mount_document(path)["sensors"].get(slot)
        return Mount() if record is None else mount_from_record(record)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        logger.warning("IMU %s: the mount file can't be used, so the slot stays invalid: %s", slot, exc)
        return Mount()


# --- the filter ------------------------------------------------------------------------------


class TiltFilter:
    """Roll and pitch from body rates and acceleration, as ``contract_obs.py`` computes them."""

    def __init__(self, tau_s: float = FILTER_TAU_S) -> None:
        self._tau = tau_s
        self._state: tuple[float, float, float] | None = None  # t, roll, pitch

    def reset(self) -> None:
        self._state = None

    def step(self, t: float, gyro: np.ndarray, accel: np.ndarray) -> tuple[float, float]:
        roll_a, pitch_a = accel_roll_pitch(accel)
        if self._state is None or t - self._state[0] > imu_slots.STALE_AFTER_S:
            roll, pitch = roll_a, pitch_a  # the first sample, or the first after a gap
        else:
            last, r, p = self._state
            dt = t - last
            gx, gy, gz = (float(v) for v in gyro)
            roll_rate = gx + math.sin(r) * math.tan(p) * gy + math.cos(r) * math.tan(p) * gz
            pitch_rate = math.cos(r) * gy - math.sin(r) * gz
            alpha = self._tau / (self._tau + dt)
            roll = alpha * (r + roll_rate * dt) + (1.0 - alpha) * roll_a
            pitch = alpha * (p + pitch_rate * dt) + (1.0 - alpha) * pitch_a
        self._state = (t, roll, pitch)
        return roll, pitch


# --- the reader ------------------------------------------------------------------------------


class ImuReader:
    """One sensor's thread: poll, filter, publish into ``slots`` and the run log."""

    def __init__(
        self,
        slot: str,
        sensor: ImuSensor,
        slots: imu_slots.ImuSlots,
        mount: Mount,
        *,
        run_log: Any = None,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self.slot = slot
        self._sensor = sensor
        self._slots = slots
        self._mount = mount
        # A log that is off counts every row it is handed as dropped.
        self._log = run_log if getattr(run_log, "state", "off") != "off" else None
        self._clock = clock
        self._filter = TiltFilter()
        self._accel: list[tuple[float, float, float]] = []
        self._last_t: float | None = None
        self._due: float | None = None
        self._failed = False
        self._logged_failed = False
        self._failures = 0
        self._last_event = -math.inf
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self) -> "ImuReader":
        self._thread = threading.Thread(target=self._run, name=f"imu-{self.slot}", daemon=True)
        self._thread.start()
        logger.info("IMU %s: reader started (%s)", self.slot, self._mount.reason or "mount recorded and levelled")
        return self

    def stop(self) -> bool:
        """End the thread; False if a read is still holding it. The slot reads invalid after."""
        self._stop.set()
        if self._thread is not None:
            self._thread.join(STOP_JOIN_S)
            if self._thread.is_alive():
                logger.warning("IMU %s: a read is still blocked %.0f s after stop", self.slot, STOP_JOIN_S)
                return False
        self._publish_invalid("reader stopped")
        return True

    def _run(self) -> None:
        while not self._stop.wait(POLL_S):
            try:
                self.poll()
            except Exception as exc:  # noqa: BLE001 - the thread must outlive any one sample
                self._fail(f"{type(exc).__name__}: {exc}")

    def poll(self) -> None:
        """One read, and a published sample when one is due."""
        try:
            sample = self._sensor.read()
        except Exception as exc:  # noqa: BLE001 - whatever the driver raises, the slot says so
            self._fail(str(exc) or type(exc).__name__)
            return
        if sample is None or sample.t == self._last_t:
            if self._last_t is not None and self._clock() - self._last_t > imu_slots.STALE_AFTER_S:
                self._fail(imu_slots.STALE)  # frozen: the run log gets its line too
            return
        age = self._clock() - sample.t
        # Checked before the stamp is kept: one from another clock must not make later ones old.
        if not -imu_slots.AHEAD_S <= age <= MAX_SAMPLE_AGE_S:
            self._fail(f"sample stamped {age:.3f} s ago")
            return
        if not all(math.isfinite(v) for v in (*sample.gyro_rad_s, *sample.accel_m_s2)):
            self._fail("reading not finite")
            return
        if not any(sample.accel_m_s2):
            self._fail("acceleration reads zero")  # no data: it would compute as a level body
            return
        if self._last_t is not None and sample.t < self._last_t:
            return
        if self._last_t is not None and sample.t - self._last_t > imu_slots.STALE_AFTER_S:
            self._fail(imu_slots.STALE)  # a read that blocked: start afresh, and log it
        self._last_t = sample.t
        self._accel.append(sample.accel_m_s2)
        if self._due is None:
            self._due = sample.t + PUBLISH_S
        if sample.t < self._due:
            return
        self._due = self._due + PUBLISH_S if sample.t - self._due < PUBLISH_S else sample.t + PUBLISH_S
        accel = np.mean(np.array(self._accel), axis=0)
        self._accel.clear()
        self._publish(sample.t, np.array(sample.gyro_rad_s), accel)

    def _publish(self, t: float, gyro_s: np.ndarray, accel_s: np.ndarray) -> None:
        self._failed = False
        self._log_change(None)
        raw = {"gyro_rad_s": gyro_s.tolist(), "accel_m_s2": accel_s.tolist()}
        mount = self._mount
        values = None
        if mount.rotation is not None:
            offset = 0.0 if mount.gyro_offset is None else mount.gyro_offset
            gyro, accel = mount.rotation @ (gyro_s - offset), mount.rotation @ accel_s
            roll, pitch = self._filter.step(t, gyro, accel)
            values = {
                "roll_rad": roll,
                "pitch_rad": pitch,
                "gyro_rad_s": gyro.tolist(),
                "accel_m_s2": accel.tolist(),
            }
        now = self._clock()
        self._slots.update(
            self.slot,
            valid=mount.levelled,
            frame=None if values is None else imu_slots.BODY_FRAME,
            values=values,
            sample_time=t,
            receive_time=now,
            reason=mount.reason,
            raw=raw,
        )
        if self._log is not None and values is not None:
            payload = imu_slots.encode_rig_imu(
                sample_time=t,
                valid=mount.levelled,
                roll=roll,
                pitch=pitch,
                gyro=tuple(values["gyro_rad_s"]),
                accel=tuple(values["accel_m_s2"]),
                frame=imu_slots.BODY_FRAME,
            )
            self._log.frame_sink("rx", LOG_BUS, imu_slots.RIG_IMU_ID_BY_SLOT[self.slot], payload, True, False, False, now)

    def _publish_invalid(self, reason: str) -> None:
        self._filter.reset()
        self._accel.clear()
        self._due = None
        self._slots.update(
            self.slot,
            valid=False,
            frame=None,
            values=None,
            sample_time=self._last_t,
            receive_time=self._clock(),
            reason=reason,
        )

    def _fail(self, reason: str) -> None:
        self._publish_invalid(reason)
        if not self._failed:
            self._failed = True
            self._failures += 1
        self._log_change(reason)

    def _log_change(self, reason: str | None) -> None:
        """One event when the sensor failed or recovered since the last one, at most one per
        ``EVENT_MIN_S``: a later call logs what this one had to hold back."""
        now = self._clock()
        if self._failed == self._logged_failed or now - self._last_event < EVENT_MIN_S:
            return
        self._last_event, self._logged_failed = now, self._failed
        what = "failed" if self._failed else "recovered"
        logger.warning("IMU %s %s%s (failures so far: %d)", self.slot, what, f": {reason}" if reason else "", self._failures)
        if self._log is not None:
            self._log.event("imu", slot=self.slot, what=what, reason=reason, failures=self._failures)
