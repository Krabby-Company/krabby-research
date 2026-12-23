"""Record how an IMU sits on the body (P2b), into the mount file the HAL reads at start.

    python -m firmware.stm.imu_level nominal zed --x right --z back [--nose-down 20]
    python -m firmware.stm.imu_level level zed

``nominal`` says which way the sensor's X and Z arrows point on the body. It clears that sensor's
earlier level step. Restart the HAL, then tip the sensor by hand and check the signs.

``level`` asks what a digital level on the body reads, averages the sensor's own readings from
the running HAL for 10 s, and records the small correction and the gyro's rest offset. The body
and the sensor must be still. Restart the HAL for it to apply.

Run it on the Orin whose HAL reads the sensor. Like ``control_tool status`` it asks the HAL only
for its state. A level can't see a sensor turned about the vertical: square it to the body by measurement.
"""

from __future__ import annotations

import argparse
import datetime as _dt
import json
import math
import os
import shutil
import sys
import time
from pathlib import Path
from typing import Any, Callable, Sequence

import numpy as np

from firmware.stm import calibration_file, imu_slots, imu_source

AVERAGE_S = 10.0
MIN_SAMPLES = 50
MAX_CORRECTION_DEG = 10.0
MAX_GYRO_SPREAD = math.radians(2.0)  # rad/s, peak to peak: the Arduino calibrator's limit
MAX_GYRO_OFFSET = math.radians(10.0)  # rad/s: likewise
MAX_ACCEL_SPREAD = 0.5  # m/s^2, peak to peak: about 3 degrees of movement

Ask = Callable[[str], str]


def body_roll_pitch(front_up_deg: float, left_up_deg: float) -> tuple[float, float]:
    """The body's roll and pitch (rad) from a level laid along it and then across it."""
    pitch = -math.radians(front_up_deg)
    return math.asin(math.sin(math.radians(left_up_deg)) / math.cos(pitch)), pitch


def solve_level(
    nominal: np.ndarray, gyro: np.ndarray, accel: np.ndarray, front_up_deg: float, left_up_deg: float
) -> dict[str, Any]:
    """The ``level`` part of a sensor's record from its rest readings (N x 3 each, sensor axes);
    ``ValueError`` if they can't be trusted."""
    if len(gyro) < MIN_SAMPLES:
        raise ValueError(f"only {len(gyro)} readings, at least {MIN_SAMPLES} are needed")
    if np.ptp(gyro, axis=0).max() > MAX_GYRO_SPREAD or np.ptp(accel, axis=0).max() > MAX_ACCEL_SPREAD:
        raise ValueError("the sensor moved during the reading")
    offset = gyro.mean(axis=0)
    if np.abs(offset).max() > MAX_GYRO_OFFSET:
        raise ValueError(f"the gyro reads {np.degrees(offset).round(1).tolist()} deg/s at rest: too much for an offset")
    roll, pitch = body_roll_pitch(front_up_deg, left_up_deg)
    correction = imu_source.level_correction(nominal, accel.mean(axis=0), roll, pitch)
    angle = math.degrees(imu_source.rotation_angle(correction))
    if angle > MAX_CORRECTION_DEG:
        raise ValueError(
            f"the sensor sits {angle:.1f} deg from its nominal direction (at most {MAX_CORRECTION_DEG:g}): "
            "check the nominal direction and the level's readings"
        )
    return {
        "correction": correction.tolist(),
        "correction_deg": angle,
        "gyro_offset_rad_s": offset.tolist(),
        "level_deg": {"front_up": front_up_deg, "left_up": left_up_deg},
        "accel_norm_m_s2": float(np.linalg.norm(accel.mean(axis=0))),
    }


def _stamp() -> dict[str, str]:
    from firmware.stm.run_log import commit_info

    return {
        "date": _dt.datetime.now().astimezone().isoformat(timespec="seconds"),
        "commit": str(commit_info().get("commit") or "unknown"),
    }


def write_record(path: Path, slot: str, record: dict[str, Any]) -> None:
    """Replace *slot*'s record, the previous file kept as ``.bak``."""
    doc = imu_source.read_mount_document(path)
    doc["sensors"][slot] = record
    if path.exists():
        shutil.copy2(path, f"{path}.bak")
    temp = path.with_name(f".{path.name}.tmp-{os.getpid()}")
    with open(temp, "w", encoding="utf-8") as f:
        json.dump(doc, f, indent=2)
        f.write("\n")
        f.flush()
        os.fsync(f.fileno())
    os.replace(temp, path)
    calibration_file._fsync_dir(str(path.parent))  # the Orins are switched off at the wall


def _ask_angle(ask: Ask, where: str, up: str, down: str) -> float:
    """A level's reading in degrees, positive when the *up* end is higher."""
    while True:
        try:
            angle = float(ask(f"Level laid {where}. What does it read, in degrees? "))
        except ValueError:
            continue
        if 0.0 <= angle < 45.0:
            break
        print("Give the size only, 0 to 45: the next question asks which end is higher.")
    if angle == 0.0:
        return 0.0
    while True:
        end = ask(f"Which end is higher, {up} or {down}? ").strip().lower()
        if end in (up, down):
            return angle if end == up else -angle


def collect(link: Any, slot: str, seconds: float) -> tuple[np.ndarray, np.ndarray]:
    """*slot*'s raw readings from the HAL's state messages for *seconds*."""
    ack = link.request("state")
    if ack is None or not ack.get("ok"):
        raise ValueError("the HAL doesn't answer")
    gyro, accel, seq, last = [], [], 0, None
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        got = link.wait_state(seq, 1.0)
        if got is None:
            raise ValueError("the HAL stopped sending its state")
        seq, state, _rx = got
        fields = ((state.get("robot") or {}).get("imu") or {}).get(slot) or {}
        age = fields.get("age_s")
        if fields.get("raw") is None or age is None or age > imu_slots.STALE_AFTER_S:
            raise ValueError(f"the {slot} IMU isn't reading: {fields.get('reason') or 'no fresh sample'}")
        if fields["sample_time"] != last:
            last = fields["sample_time"]
            gyro.append(fields["raw"]["gyro_rad_s"])
            accel.append(fields["raw"]["accel_m_s2"])
    return np.array(gyro), np.array(accel)


def main(argv: Sequence[str] | None = None, ask: Ask = input) -> int:
    parser = argparse.ArgumentParser(prog="python -m firmware.stm.imu_level", description=__doc__.split("\n\n")[0])
    parser.add_argument("--file", type=Path, help="the mount file (default: beside $KRABBY_CALIBRATION_FILE)")
    commands = parser.add_subparsers(dest="command", required=True)
    nominal = commands.add_parser("nominal", help="which way the sensor's X and Z arrows point on the body")
    nominal.add_argument("slot", choices=imu_slots.IMU_SLOTS)
    nominal.add_argument("--x", required=True, choices=sorted(imu_source.DIRECTIONS))
    nominal.add_argument("--z", required=True, choices=sorted(imu_source.DIRECTIONS))
    nominal.add_argument("--nose-down", type=float, default=0.0, metavar="DEG", help="then pitched nose down by this much")
    level = commands.add_parser("level", help="the correction and gyro offset, from a digital level on the body")
    level.add_argument("slot", choices=imu_slots.IMU_SLOTS)
    level.add_argument("--socket", help="the HAL's control socket")
    args = parser.parse_args(argv)
    path = args.file or imu_source.mount_path()
    if path is None:
        parser.error("give --file: $KRABBY_CALIBRATION_FILE isn't set here")
    try:
        if args.command == "nominal":
            rotation = imu_source.nominal_rotation(args.x, args.z, args.nose_down)
            arrows = {"x": args.x, "z": args.z, "nose_down_deg": args.nose_down}
            write_record(path, args.slot, {**_stamp(), "arrows": arrows, "nominal": rotation.tolist(), "level": None})
            print(f"{args.slot}: nominal direction written to {path}; not levelled. Restart the HAL to use it.")
            return 0
        record = imu_source.read_mount_document(path)["sensors"].get(args.slot)
        if record is None:
            raise ValueError(f"{path} has no nominal direction for {args.slot}: record it first")
        front = _ask_angle(ask, "along the body, front to back", "front", "back")
        left = _ask_angle(ask, "across the body, left to right", "left", "right")
        from firmware.stm import control_tool

        link = control_tool.Link.open_socket(
            args.socket or os.environ.get(control_tool.SOCKET_ENV) or control_tool.DEFAULT_SOCKET
        )
        try:
            print(f"Reading for {AVERAGE_S:.0f} s: keep everything still.")
            gyro, accel = collect(link, args.slot, AVERAGE_S)
        finally:
            link.close()
        solved = solve_level(np.asarray(record["nominal"], dtype=float), gyro, accel, front, left)
        write_record(path, args.slot, {**record, "level": {**_stamp(), **solved}})
    except (OSError, ValueError, KeyError) as exc:
        print(f"imu_level: nothing written: {exc}", file=sys.stderr)
        return 1
    print(
        f"{args.slot}: levelled, {solved['correction_deg']:.2f} deg from nominal, acceleration "
        f"{solved['accel_norm_m_s2']:.2f} m/s^2; written to {path}. Restart the HAL to use it."
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
