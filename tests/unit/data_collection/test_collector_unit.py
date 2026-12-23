"""Unit tests for data_collection.collector (topic catalog + mocked run loop)."""

from __future__ import annotations

import errno
import shutil
import threading
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest
import zmq

from data_collection.collector import HalDataCollector, _topic_msgtype_catalog
from data_collection.serialization import (
    BASE_TWIST_TOPIC,
    IMU_TOPIC,
    JOINTS_STATE_TOPIC,
    catalog_camera_topic,
)
from data_collection.config import (
    DataCollectorConfig,
    HalEndpoints,
    TopicEnable,
    load_config,
)
from hal.client.data_structures.hardware import HardwareObservations, SensorObservation
from tests.helpers import create_dummy_hw_obs

pytest.importorskip("rosbags.rosbag2")
from rosbags.rosbag2 import Reader
from rosbags.typesys import get_typestore
from rosbags.typesys.stores import Stores

from data_collection.tools.camera_times import camera_report  # noqa: E402


def _cfg(tmp: Path) -> DataCollectorConfig:
    return DataCollectorConfig(
        hal=HalEndpoints("inproc://a", "inproc://b"),
        output_dir=tmp / "out",
        topics=TopicEnable(),
        camera_encode="raw",
    )


def test_topic_msgtype_catalog_respects_flags() -> None:
    cfg = DataCollectorConfig(
        hal=HalEndpoints("x", "y"),
        output_dir=Path("/tmp/z"),
        topics=TopicEnable(
            joints_state=False, joints_command=False, imu=False, base_twist=False
        ),
        camera_encode="raw",
    )
    pairs = _topic_msgtype_catalog(cfg)
    topics = {p[0] for p in pairs}
    assert JOINTS_STATE_TOPIC not in topics
    assert IMU_TOPIC not in topics
    assert catalog_camera_topic("front_rgbd", "rgb") in topics


def test_topic_msgtype_catalog_h265_suffix() -> None:
    cfg = DataCollectorConfig(
        hal=HalEndpoints("x", "y"),
        output_dir=Path("/tmp/z"),
        topics=TopicEnable(
            joints_state=False, joints_command=False, imu=False, base_twist=False
        ),
        camera_encode="h265",
    )
    pairs = _topic_msgtype_catalog(cfg)
    topics = {p[0] for p in pairs}
    assert catalog_camera_topic("front_rgbd", "rgb_h265") in topics
    assert catalog_camera_topic("belly_left_tof", "depth_h265") in topics
    assert catalog_camera_topic("belly_left_tof", "rgb_h265") not in topics


def test_topic_msgtype_catalog_includes_proprioception() -> None:
    cfg = DataCollectorConfig(
        hal=HalEndpoints("x", "y"),
        output_dir=Path("/tmp/z"),
        camera_encode="raw",
    )
    pairs = _topic_msgtype_catalog(cfg)
    topics = {p[0] for p in pairs}
    assert JOINTS_STATE_TOPIC in topics
    assert IMU_TOPIC in topics
    assert BASE_TWIST_TOPIC in topics


def test_hal_data_collector_run_no_bag_exits(tmp_path: Path) -> None:
    ctx = zmq.Context()
    cfg = _cfg(tmp_path)
    coll = HalDataCollector(cfg, ctx)
    coll._bag = None
    stop = threading.Event()
    coll.run(stop)
    ctx.term()


def test_hal_data_collector_run_writes_via_mock(tmp_path: Path) -> None:
    ctx = zmq.Context()
    cfg = _cfg(tmp_path)
    cfg.rates.default_images_hz = 1000.0
    cfg.rates.joints_imu_hz = 1000.0
    coll = HalDataCollector(cfg, ctx)

    ts = get_typestore(Stores.LATEST)
    mock_bag = MagicMock()
    mock_bag.typestore = ts
    coll._bag = mock_bag

    stop_evt = threading.Event()
    polls = {"n": 0}

    def poll_side_effect(timeout_ms: int = 10):
        polls["n"] += 1
        if polls["n"] > 4:
            stop_evt.set()
            return None
        o = create_dummy_hw_obs(camera_height=8, camera_width=8)
        o.timestamp_ns = 9_000_000_000 + polls["n"]
        return o
    coll._client = MagicMock()
    coll._client.poll.side_effect = poll_side_effect

    coll.run(stop_evt)

    assert mock_bag.write_messages.called
    ctx.term()


def test_hal_data_collector_close_bag_oserror_logged(tmp_path: Path, caplog: pytest.LogCaptureFixture) -> None:
    import logging

    ctx = zmq.Context()
    cfg = _cfg(tmp_path)
    coll = HalDataCollector(cfg, ctx)
    mock_bag = MagicMock()
    mock_bag.close.side_effect = OSError("disk")
    coll._bag = mock_bag
    with caplog.at_level(logging.ERROR):
        coll.close()
    assert "Error closing bag" in caplog.text
    ctx.term()


def test_hal_data_collector_run_oserror_stops_loop(tmp_path: Path) -> None:
    ctx = zmq.Context()
    cfg = _cfg(tmp_path)
    cfg.rates.default_images_hz = 1000.0
    cfg.rates.joints_imu_hz = 1000.0
    coll = HalDataCollector(cfg, ctx)

    ts = get_typestore(Stores.LATEST)
    mock_bag = MagicMock()
    mock_bag.typestore = ts
    mock_bag.write_messages.side_effect = OSError("disk full")
    coll._bag = mock_bag

    obs = create_dummy_hw_obs(camera_height=8, camera_width=8)
    obs.timestamp_ns = 1_000_000_000
    coll._client = MagicMock()
    coll._client.poll.return_value = obs

    stop = threading.Event()
    coll.run(stop)
    assert mock_bag.write_messages.called
    ctx.term()


def test_start_collector_thread_stops_and_closes(tmp_path: Path) -> None:
    from data_collection.collector import start_collector_thread

    ctx = zmq.Context()
    cfg = _cfg(tmp_path)
    stop = threading.Event()
    coll, th = start_collector_thread(cfg, ctx, stop)
    coll._bag = None
    th.start()
    th.join(timeout=2.0)
    assert not th.is_alive()
    ctx.term()


STAND_YAML = Path(__file__).resolve().parents[3] / "data_collection" / "config" / "stand.yaml"
DEPTH_TOPIC = catalog_camera_topic("belly_left_tof", "depth")


class _StandRun:
    """Runs the collector on the stand settings; each step is one observation or one wait."""

    def __init__(self, out: Path, **settings) -> None:
        self.out = out
        self.polls = 0
        self.flag = out / "RECORD"
        self.cfg = load_config(STAND_YAML)
        self.cfg.output_dir = out
        self.cfg.rates.default_images_hz = 1e9  # every observation, however fast the test polls
        for name, value in settings.items():
            setattr(self.cfg, name, value)
        self.ctx = zmq.Context()
        self.collector = HalDataCollector(self.cfg, self.ctx)
        self.collector._client = MagicMock()

    def play(self, *steps) -> None:
        """An observation step is polled while recording; a callable runs during a paused wait."""
        todo = list(steps)
        stop = MagicMock()
        stop.is_set.side_effect = lambda: not todo

        def poll(timeout_ms: int):
            self.polls += 1
            if callable(todo[0]):  # done with this recording: the step changes the files
                todo.pop(0)()
                return None
            return HardwareObservations.from_bytes(todo.pop(0).to_bytes())

        def wait(timeout: float) -> None:
            if todo:
                assert callable(todo[0]), "the collector paused while it should record"
                todo.pop(0)()

        self.collector._client.poll.side_effect = poll
        stop.wait.side_effect = wait
        self.collector.run(stop)
        self.collector.close()
        self.ctx.term()

    def bags(self) -> list[list[tuple[int, int, np.ndarray]]]:
        """Per closed bag: (row time, frame time, depth) of every small-camera row."""
        ts = get_typestore(Stores.LATEST)
        out = []
        for bag in sorted(p for p in self.out.iterdir() if p.is_dir()):
            rows = []
            with Reader(bag) as reader:
                for conn, row_ns, raw in reader.messages():
                    if conn.topic == DEPTH_TOPIC:
                        msg = ts.deserialize_cdr(raw, conn.msgtype)
                        depth = np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.width)
                        stamp = msg.header.stamp
                        rows.append((row_ns, stamp.sec * 10**9 + stamp.nanosec, depth))
            out.append(rows)
        return out


def _depth_obs(row_ns: int, depth: np.ndarray, frame_time_ns: int) -> HardwareObservations:
    obs = create_dummy_hw_obs(camera_height=8, camera_width=8)
    obs.timestamp_ns = row_ns
    obs.rgbd_by_catalog_id = {
        "belly_left_tof": SensorObservation(channels={"depth": depth}, frame_time_ns=frame_time_ns)
    }
    return obs


def test_stand_recording_keeps_depth_and_frame_times_and_follows_the_record_file(tmp_path: Path) -> None:
    run = _StandRun(tmp_path, min_free_fraction=0.0)  # however full this machine's disk is
    depth = np.random.default_rng(0).uniform(0.15, 2.5, (3, 100, 100)).astype(np.float32)
    t = 1_700_000_000_000_000_000
    closed = []
    run.play(
        run.flag.touch,
        _depth_obs(t, depth[0], t - 60),
        _depth_obs(t + 40, depth[0], t - 60),  # stuck: the same frame again
        _depth_obs(t + 80, np.zeros_like(depth[0]), 0),  # no frame
        run.flag.unlink,
        lambda: closed.extend(run.bags()),  # readable now, with the recorder still running
        run.flag.touch,
        _depth_obs(t + 120, depth[1], t + 100),
        run.flag.unlink,
    )
    assert len(closed) == 1
    first, second = run.bags()
    assert [(row, frame) for row, frame, _ in first] == [(t, t - 60), (t + 40, t - 60), (t + 80, 0)]
    np.testing.assert_array_equal(first[0][2], depth[0])
    assert not first[2][2].any()
    assert [(row, frame) for row, frame, _ in second] == [(t + 120, t + 100)]
    np.testing.assert_array_equal(second[0][2], depth[1])


@pytest.mark.parametrize("cause", ["full disk", "failed write"])
def test_stand_recording_ends_on_a_full_disk_or_failed_write_and_deletes_nothing(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, cause: str
) -> None:
    run = _StandRun(tmp_path, rotation_max_minutes=0.0)  # a new bag, and a disk check, after every row
    depth = np.ones((100, 100), dtype=np.float32)
    disk = {"free": 500}
    monkeypatch.setattr(
        shutil, "disk_usage", lambda _p: SimpleNamespace(total=1000, used=0, free=disk["free"])
    )
    write_messages = run.collector._bag.write_messages

    def fail() -> None:
        if cause == "full disk":
            disk["free"] = 99
        else:
            run.collector._bag.write_messages = MagicMock(side_effect=OSError(errno.EIO, "I/O error"))

    polls_when_off = []

    def recover() -> None:
        run.bags()  # raises if a bag is still open
        polls_when_off.append(run.polls)
        disk["free"] = 500
        run.collector._bag.write_messages = write_messages

    run.play(
        run.flag.touch,
        _depth_obs(1, depth, 1),
        fail,
        _depth_obs(2, depth, 2),
        recover,
        lambda: polls_when_off.append(run.polls),
        run.flag.unlink,
        run.flag.touch,
        _depth_obs(3, depth, 3),
        run.flag.unlink,
    )
    assert polls_when_off[0] == polls_when_off[1]  # off until RECORD is made again, not until it could
    rows = [row for bag in run.bags() for row, _, _ in bag]
    assert rows == ([1, 2, 3] if cause == "full disk" else [1, 3])


def test_camera_report_tells_a_live_camera_from_a_missing_a_stuck_and_a_paused_one(tmp_path: Path) -> None:
    depth, t, tick = np.ones((8, 8), dtype=np.float32), 1_700_000_000_000_000_000, 400_000_000
    for name, rows in {
        "live": [(t + i * tick, t + i * tick - 50_000_000) for i in range(4)],
        "missing": [(t + i * tick, 0) for i in range(4)],
        "stuck": [(t + i * tick, t) for i in range(4)],  # the last row is 1.2 s after its frame
        "paused": [(t, t), (t + 2 * tick, t + 2 * tick)],
    }.items():
        out = tmp_path / name
        out.mkdir()
        run = _StandRun(out, min_free_fraction=0.0)
        run.play(run.flag.touch, *(_depth_obs(row, depth, frame) for row, frame in rows), run.flag.unlink)
        report = camera_report([p for p in out.iterdir() if p.is_dir()])
        assert report["belly_right_tof"] == (False, "NOT THERE: no rows")  # never opened
        ok, line = report["belly_left_tof"]
        assert (ok, line.split(":")[0].split(",")[0]) == {
            "live": (True, "there"),
            "missing": (False, "NOT THERE in 4 rows"),
            "stuck": (False, "NOT THERE in 1 rows"),
            "paused": (False, "GAP"),
        }[name]
