"""SEN0581 protocol parser and depth conversion (recorded fixtures, no hardware)."""

from __future__ import annotations

import re
import struct
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from hal.server.jetson.sen0581_read import read_frames, summarize
from hal.server.jetson.sen0581_tof_camera import (
    SEN0581_FRAME_BYTES,
    SEN0581_HEIGHT,
    SEN0581_WIDTH,
    Sen0581FrameParser,
    Sen0581TofCamera,
    parse_sen0581_frame,
    sen0581_depth_u8_to_meters,
)

_FIXTURES = Path(__file__).resolve().parent / "fixtures" / "sen0581"


@pytest.fixture(scope="module")
def frame0() -> bytes:
    return (_FIXTURES / "frame_0.bin").read_bytes()


def test_fixture_frame_shape_dtype_meters(frame0: bytes) -> None:
    assert len(frame0) == SEN0581_FRAME_BYTES
    depth = parse_sen0581_frame(frame0)
    assert depth.shape == (SEN0581_HEIGHT, SEN0581_WIDTH)
    assert depth.dtype == np.float32
    assert float(np.nanmin(depth)) >= 0.0
    assert np.any(depth > 0.0)
    assert float(depth.max()) < 2.5  # the farthest a UNIT=0 byte can say


def test_invalid_u8_maps_to_zero() -> None:
    raw = np.array([[51, 255], [0, 102]], dtype=np.uint8)
    meters = sen0581_depth_u8_to_meters(raw)
    assert meters.dtype == np.float32
    assert meters[0, 0] == pytest.approx(0.1)
    assert meters[0, 1] == 0.0
    assert meters[1, 0] == 0.0
    assert meters[1, 1] == pytest.approx(0.4)


def test_parser_three_frames_blob() -> None:
    blob = (_FIXTURES / "three_frames.bin").read_bytes()
    parser = Sen0581FrameParser()
    frames = parser.feed(blob)
    assert len(frames) == 3
    for fr in frames:
        assert fr.shape == (SEN0581_HEIGHT, SEN0581_WIDTH)
        assert fr.dtype == np.float32


def test_parser_recovers_from_truncated_then_complete(frame0: bytes) -> None:
    trunc = (_FIXTURES / "truncated_frame.bin").read_bytes()
    assert len(trunc) < SEN0581_FRAME_BYTES
    parser = Sen0581FrameParser()
    assert parser.feed(trunc) == []
    # Complete the truncated head, then a full following frame.
    need = SEN0581_FRAME_BYTES - len(trunc)
    frames = parser.feed(frame0[-need:] + frame0)
    assert len(frames) >= 1
    assert frames[0].shape == (SEN0581_HEIGHT, SEN0581_WIDTH)


def test_parser_resyncs_mid_stream() -> None:
    mid = (_FIXTURES / "mid_stream.bin").read_bytes()
    parser = Sen0581FrameParser()
    frames = parser.feed(mid)
    assert len(frames) >= 2
    for fr in frames:
        assert fr.shape == (SEN0581_HEIGHT, SEN0581_WIDTH)


def test_parse_rejects_bad_header() -> None:
    with pytest.raises(ValueError, match="header"):
        parse_sen0581_frame(b"\x00\x00" + bytes(SEN0581_FRAME_BYTES - 2))


class _FakeSensor:
    """Serial port of a sensor that encodes ``mm`` in whichever unit it was last told to use."""

    def __init__(self, mm: np.ndarray) -> None:
        self.mm = mm
        self.unit = 1  # as the driver before P6d1 left it
        self.frames_left = 0

    def write(self, data: bytes) -> None:
        if (m := re.fullmatch(rb"AT\+UNIT=(\d+)\r", data)) is not None:
            self.unit = int(m[1])

    def read(self, _size: int) -> bytes:
        if self.frames_left == 0:
            time.sleep(0.005)
            return b""
        self.frames_left -= 1
        level = self.mm / self.unit if self.unit else 5.1 * np.sqrt(self.mm)
        pixels = np.where(self.mm > 0, np.clip(level, 0, 255), 255).astype(np.uint8)
        head = b"\x00\xff" + struct.pack("<H", 16 + pixels.size) + bytes(16)
        return head + pixels.tobytes()

    def reset_input_buffer(self) -> None: ...

    def close(self) -> None: ...


def test_distances_survive_the_driver_and_a_silent_sensor_keeps_its_frame_time(monkeypatch) -> None:
    mm = np.linspace(150.0, 2400.0, SEN0581_HEIGHT * SEN0581_WIDTH).reshape(SEN0581_HEIGHT, SEN0581_WIDTH)
    mm[0, 0] = 0.0  # no reading
    sensor = _FakeSensor(mm)
    monkeypatch.setitem(sys.modules, "serial", SimpleNamespace(Serial=lambda *a, **k: sensor))
    camera = Sen0581TofCamera((SEN0581_WIDTH, SEN0581_HEIGHT), "", 19, sen0581_device="fake", ready_timeout_s=0.0)
    try:
        assert camera.get_camera_frames() == (None, None)
        assert camera.last_frame_time_ns == 0
        before = time.time_ns()
        sensor.frames_left = 1
        depth, times = read_frames(camera, 0.2)
        assert len(times) == 1  # the sensor went silent: one frame, not one per poll
        assert before <= times[0] <= time.time_ns()
        camera.get_camera_frames()
        assert camera.last_frame_time_ns == times[0]
    finally:
        camera.close()
    assert depth[0, 0, 0] == 0.0
    # One step of the sensor's own scale: 5 mm at 0.15 m, 19 mm at 2.4 m.
    step_m = (2.0 * 5.1 * np.sqrt(mm) + 1.0) / 5.1**2 * 0.001
    seen = mm > 0
    assert np.all(np.abs(depth[0] - mm * 0.001)[seen] <= step_m[seen] + 1e-6)


def test_summary_of_a_wall() -> None:
    depth = np.full((3, SEN0581_HEIGHT, SEN0581_WIDTH), 0.6, dtype=np.float32)
    for rows in (slice(0, 10), slice(-10, None)):
        for cols in (slice(0, 10), slice(-10, None)):
            depth[:, rows, cols] = 0.8
    depth[:, 20:40, :] = 0.0  # a fifth of the picture has no reading
    depth[:, 45:50, 45:55] = 0.0  # half of the middle
    ms = 1_000_000
    s = summarize(depth, np.array([50, 100, 200]) * ms, start_ns=0, end_ns=600 * ms)
    assert s["middle_m"] == pytest.approx(0.6)
    assert s["middle_share"] == pytest.approx(0.5)
    assert s["corners_m"] == pytest.approx(0.8)
    assert s["reading_share"] == pytest.approx(0.795)
    assert s["frames_per_s"] == pytest.approx(5.0)
    assert s["longest_gap_s"] == pytest.approx(0.4)  # silent from the last frame to the end
