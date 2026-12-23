"""Read one SEN0581 without the HAL and check it against a tape measure.

Usage: ``python -m hal.server.jetson.sen0581_read /dev/krabby-tof-rear --seconds 10 --out wall.npz``

Stop the HAL first: it holds the same serial port.
"""

from __future__ import annotations

import argparse
import sys
import time

import numpy as np

from hal.server.jetson.sen0581_tof_camera import (
    SEN0581_HEIGHT,
    SEN0581_WIDTH,
    Sen0581TofCamera,
)

PATCH = 10  # pixels along each side of the middle and corner patches


def _median_m(pixels: np.ndarray) -> float:
    valid = pixels[pixels > 0.0]
    return float(np.median(valid)) if valid.size else float("nan")


def summarize(depth: np.ndarray, frame_time_ns: np.ndarray, start_ns: int, end_ns: int) -> dict[str, float]:
    """Distances (m), shares of pixels with a reading, and timing of the frames read from start to end.

    A camera that is silent at either end of the reading shows in the rate and the longest gap.
    """
    h, w = depth.shape[1:]
    top, left = (h - PATCH) // 2, (w - PATCH) // 2
    rows = np.r_[0:PATCH, h - PATCH : h]
    cols = np.r_[0:PATCH, w - PATCH : w]
    middle = depth[:, top : top + PATCH, left : left + PATCH]
    return {
        "middle_m": _median_m(middle),
        "middle_share": float(np.mean(middle > 0.0)),
        "corners_m": _median_m(depth[:, rows][:, :, cols]),
        "reading_share": float(np.mean(depth > 0.0)),
        "frames_per_s": len(frame_time_ns) / ((end_ns - start_ns) * 1e-9),
        "longest_gap_s": float(np.diff(np.r_[start_ns, frame_time_ns, end_ns]).max() * 1e-9),
    }


def read_frames(camera: Sen0581TofCamera, seconds: float) -> tuple[np.ndarray, np.ndarray]:
    """Every new frame for ``seconds``: ``(N, H, W)`` meters and ``(N,)`` arrival times."""
    frames: list[np.ndarray] = []
    times: list[int] = []
    last = 0
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        _, depth = camera.get_camera_frames()
        if depth is not None and camera.last_frame_time_ns != last:
            last = camera.last_frame_time_ns
            frames.append(depth)
            times.append(last)
        time.sleep(0.005)
    return (
        np.array(frames, dtype=np.float32).reshape(-1, SEN0581_HEIGHT, SEN0581_WIDTH),
        np.array(times, dtype=np.int64),
    )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("device", help="serial path, e.g. /dev/krabby-tof-belly-right")
    parser.add_argument("--seconds", type=float, default=10.0)
    parser.add_argument("--out", help="save the frames here (.npz: depth_m, frame_time_ns)")
    args = parser.parse_args()

    camera = Sen0581TofCamera(
        (SEN0581_WIDTH, SEN0581_HEIGHT), "", 19, sen0581_device=args.device
    )
    try:
        start_ns = time.time_ns()
        depth, times = read_frames(camera, args.seconds)
        end_ns = time.time_ns()
    finally:
        camera.close()
    if args.out:
        np.savez_compressed(args.out, depth_m=depth, frame_time_ns=times)
    if len(times) == 0:
        print(f"no frames in {args.seconds:g} s: is the HAL still running?")
        return 1
    s = summarize(depth, times, start_ns, end_ns)
    print(f"middle   {s['middle_m']:.3f} m, from {s['middle_share']:.0%} of its pixels")
    print(f"corners  {s['corners_m']:.3f} m")
    print(f"readings {s['reading_share']:.0%} of pixels")
    print(f"frames   {len(times)}, {s['frames_per_s']:.1f} a second, longest gap {s['longest_gap_s']:.2f} s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
