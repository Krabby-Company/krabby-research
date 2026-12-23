"""Was every camera there throughout a recording? One line per camera, from closed bags.

A camera is there when its frame time isn't 0 and is within 1 s of the row's own time: a missing
camera has no rows or frame time 0, and a stuck one repeats an old one. Exit 1 when a camera wasn't there,
or its rows have a gap over 0.5 s.

Usage: ``python -m data_collection.tools.camera_times <bag folder> [<bag folder> ...]``
"""

from __future__ import annotations

import sys
import time
from pathlib import Path

import numpy as np
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore

MAX_AGE_S = 1.0
MAX_GAP_S = 0.5


def camera_report(bags: list[Path]) -> dict[str, tuple[bool, str]]:
    """Camera name -> (there throughout, one line about it)."""
    ts = get_typestore(Stores.LATEST)
    times: dict[str, list[tuple[int, int]]] = {}  # (row time, frame time) in ns
    for bag in bags:
        with Reader(bag) as reader:
            depth = [c for c in reader.connections if c.topic.startswith("/camera/") and c.topic.endswith("/depth")]
            for conn in depth:  # a camera that never opened has a topic but no rows
                times.setdefault(conn.topic.split("/")[2], [])
            for conn, row_ns, raw in reader.messages(connections=depth):
                stamp = ts.deserialize_cdr(raw, conn.msgtype).header.stamp
                times[conn.topic.split("/")[2]].append((row_ns, stamp.sec * 10**9 + stamp.nanosec))
    report = {}
    for name, pairs in sorted(times.items()):
        if not pairs:
            report[name] = (False, "NOT THERE: no rows")
            continue
        rows, frames = np.array(sorted(pairs), dtype=np.int64).T
        gone = rows[(frames == 0) | (np.abs(rows - frames) > MAX_AGE_S * 1e9)]
        gap_s = np.diff(rows).max(initial=0) * 1e-9
        first = time.strftime("%H.%M.%S", time.localtime(gone[0] * 1e-9)) if gone.size else ""
        verdict = f"NOT THERE in {gone.size} rows, first at {first}" if gone.size else "GAP" if gap_s > MAX_GAP_S else "there"
        span_s = (rows[-1] - rows[0]) * 1e-9
        report[name] = (verdict == "there", f"{verdict}: {len(rows)} rows over {span_s:.1f} s, longest gap {gap_s:.2f} s")
    return report


if __name__ == "__main__":
    result = camera_report([Path(p) for p in sys.argv[1:]])
    for camera, (_, line) in result.items():
        print(f"{camera:16} {line}")
    sys.exit(0 if result and all(ok for ok, _ in result.values()) else 1)
