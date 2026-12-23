"""The robot state's two IMU slots, and the desk rig's IMU frame (P2 B2).

``ImuSlots`` holds the latest sample per slot (``zed``, ``separate``) with the keys B1 fixed:
``valid``, ``frame``, ``values``, ``sample_time``, ``receive_time``. Until something writes a
slot it reads invalid and empty (never placeholder zeros). ``KrabbyMCUCANSDK`` owns one
(``sdk.imu``); ``firmware.stm.robot_state`` reads it. The robot's own IMUs write here too
(``firmware.stm.imu_source``), in the body frame, with ``reason`` (why a slot is invalid) and
``raw`` (the reading in the sensor's own axes, for ``firmware.stm.imu_level``).

``judge`` is the rule for reading a slot: it is valid only if its source says so and its sample
is at most ``STALE_AFTER_S`` old and not stamped more than ``AHEAD_S`` after now.

On the desk the rig sends IMU samples as rig-only CAN frames (``RIG_IMU_IDS``), which the SDK
decodes only when every bus it opened is virtual (``firmware.sim.rig_guard``). On real buses
those ids are ignored like any id the SDK doesn't know. The run log keeps the robot's own IMU
samples as the same rows, with the frame code ``body``.
"""

from __future__ import annotations

import math
import struct
import threading
from typing import Any

IMU_SLOTS = ("zed", "separate")

# The contract's limits on a sample's age (obs_contract.json, stale_s.imu and imu_ahead).
STALE_AFTER_S = 0.150
AHEAD_S = 0.005
STALE = "stale"  # the reason a slot gets from its sample's age alone

# Rig-only ids, free in krabby.dbc and outside every id block the SDK matches.
RIG_IMU_IDS = {0x7E0: "zed", 0x7E1: "separate"}
RIG_IMU_ID_BY_SLOT = {slot: can_id for can_id, slot in RIG_IMU_IDS.items()}

# Frame names an IMU row can carry, by code.
BODY_FRAME = "body"  # the robot body: +X front, +Y left, +Z up (obs_contract.json)
RIG_IMU_FRAMES = {1: "rig_body", 2: BODY_FRAME}
_FRAME_CODE = {name: code for code, name in RIG_IMU_FRAMES.items()}

# sample_time (f64, host monotonic s), valid (u8), frame code (u8), roll, pitch (rad),
# gyro x/y/z (rad/s), accel x/y/z (m/s^2) as f32. 42 bytes, padded to the FD length 48.
_RIG_IMU_STRUCT = struct.Struct("<dBB8f")
RIG_IMU_FRAME_LEN = 48


def empty_slot() -> dict[str, Any]:
    return {
        "valid": False,
        "frame": None,
        "values": None,
        "sample_time": None,
        "receive_time": None,
        "reason": "no source",
        "raw": None,
    }


def judge(slot: dict[str, Any], now: float) -> dict[str, Any]:
    """*slot* as it reads at *now*: ``age_s`` added, and ``valid`` false with a ``reason`` when
    the sample is too old, stamped ahead of now, or not stamped at all."""
    out = dict(slot)
    sample_time = out["sample_time"]
    age = None if sample_time is None else now - sample_time
    out["age_s"] = age
    if out["valid"] and (age is None or not -AHEAD_S <= age <= STALE_AFTER_S):
        out["valid"], out["reason"] = False, STALE
    return out


def encode_rig_imu(
    *,
    sample_time: float,
    valid: bool,
    roll: float,
    pitch: float,
    gyro: tuple[float, float, float],
    accel: tuple[float, float, float],
    frame: str = "rig_body",
) -> bytes:
    """One rig IMU frame's payload (``RIG_IMU_FRAME_LEN`` bytes)."""
    payload = _RIG_IMU_STRUCT.pack(
        float(sample_time),
        1 if valid else 0,
        _FRAME_CODE[frame],
        float(roll),
        float(pitch),
        *(float(v) for v in gyro),
        *(float(v) for v in accel),
    )
    return payload.ljust(RIG_IMU_FRAME_LEN, b"\0")


def _finite(value: float) -> float | None:
    return float(value) if math.isfinite(value) else None


def decode_rig_imu(payload: bytes) -> dict[str, Any]:
    """A rig IMU payload as slot fields (without ``receive_time``). Raises on a bad frame."""
    if len(payload) < _RIG_IMU_STRUCT.size:
        raise ValueError(f"rig IMU frame too short: {len(payload)} bytes")
    sample_time, valid, code, roll, pitch, gx, gy, gz, ax, ay, az = _RIG_IMU_STRUCT.unpack_from(
        payload
    )
    if code not in RIG_IMU_FRAMES:
        raise ValueError(f"unknown rig IMU frame code {code}")
    return {
        "valid": bool(valid),
        "frame": RIG_IMU_FRAMES[code],
        "values": {
            "roll_rad": _finite(roll),
            "pitch_rad": _finite(pitch),
            "gyro_rad_s": [_finite(gx), _finite(gy), _finite(gz)],
            "accel_m_s2": [_finite(ax), _finite(ay), _finite(az)],
        },
        "sample_time": _finite(sample_time),
    }


class ImuSlots:
    """The latest sample per IMU slot, thread-safe."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._slots: dict[str, dict[str, Any]] = {slot: empty_slot() for slot in IMU_SLOTS}

    def update(
        self,
        slot: str,
        *,
        valid: bool,
        frame: str | None,
        values: dict[str, Any] | None,
        sample_time: float | None,
        receive_time: float,
        reason: str | None = None,
        raw: dict[str, Any] | None = None,
    ) -> None:
        if slot not in self._slots:
            raise ValueError(f"unknown IMU slot {slot!r}; slots are {IMU_SLOTS}")
        with self._lock:
            self._slots[slot] = {
                "valid": bool(valid),
                "frame": frame,
                "values": values,
                "sample_time": sample_time,
                "receive_time": receive_time,
                "reason": None if valid else reason or "invalid at its source",
                "raw": raw,
            }

    def snapshot(self) -> dict[str, dict[str, Any]]:
        """A deep-enough copy of both slots (values lists copied)."""
        with self._lock:
            out = {}
            for slot, fields in self._slots.items():
                copy = dict(fields)
                for key in ("values", "raw"):
                    if isinstance(copy[key], dict):
                        copy[key] = {k: list(v) if isinstance(v, list) else v for k, v in copy[key].items()}
                out[slot] = copy
            return out
