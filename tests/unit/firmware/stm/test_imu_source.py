"""P2b: an IMU's readings to its robot-state slot. Body signs, the level step, and every way a
reading can be missing, frozen or on another clock: each must read invalid, never level or steady.

Fake sensors and a fake clock, polled directly: no thread, no bus, no wait."""

from __future__ import annotations

import json
import math

import pytest

np = pytest.importorskip("numpy")

from firmware.stm import imu_level, imu_slots, imu_source, run_log, run_log_reader  # noqa: E402
from firmware.stm.imu_source import RawSample, SensorError, nominal_rotation  # noqa: E402

# Sensor to body, written out: each column is where that sensor arrow points (front, left, up).
FLAT = np.eye(3)  # the LSM6DSO beside the Orin
_S, _C = math.sin(math.radians(25.0)), math.cos(math.radians(25.0))
CAMERA = np.array([[0.0, _S, -_C], [-1.0, 0.0, 0.0], [0.0, _C, _S]])  # X right, Y up, Z back, nose 25 deg down


class Rig:
    """A reader on a fake clock; ``sensor`` is what its next read returns or raises."""

    def __init__(self, mount, log=None):
        self.now = 1000.0
        self.slots = imu_slots.ImuSlots()
        self.mount = mount
        self.next = None
        self.reader = imu_source.ImuReader("zed", self, self.slots, mount, run_log=log, clock=lambda: self.now)

    def read(self):
        if isinstance(self.next, Exception):
            raise self.next
        return self.next

    def feed(self, roll=0.0, pitch=0.0, gyro_body=(0.0, 0.0, 0.0), sensor_to_body=FLAT, age=0.002):
        """One poll, 5 ms on, of a sensor on a body at this attitude and rate."""
        self.now += 0.005
        gyro = sensor_to_body.T @ np.array(gyro_body)
        accel = sensor_to_body.T @ imu_source.rest_accel(roll, pitch)
        self.next = RawSample(self.now - age, tuple(gyro), tuple(accel))
        self.reader.poll()

    def slot(self):
        return imu_slots.judge(self.slots.snapshot()["zed"], self.now)


def levelled(rotation):
    return imu_source.Mount(rotation=rotation, gyro_offset=np.zeros(3), levelled=True)


@pytest.mark.parametrize("sensor_to_body", [FLAT, CAMERA], ids=["flat", "camera"])
@pytest.mark.parametrize(
    "roll_rate, pitch_rate, sign",
    [(0.5, 0.0, "left side going up: roll and x rate positive"), (0.0, -0.5, "nose going up: pitch and y rate negative")],
)
def test_a_moving_body_reads_right_in_the_body_frame(sensor_to_body, roll_rate, pitch_rate, sign):
    rig = Rig(levelled(sensor_to_body))
    roll = pitch = 0.0
    for _ in range(100):
        rig.feed(roll, pitch, (roll_rate, pitch_rate, 0.0), sensor_to_body)
        roll, pitch = roll + roll_rate * 0.005, pitch + pitch_rate * 0.005
    slot = rig.slot()
    values = slot["values"]
    assert slot["valid"] and slot["frame"] == "body"
    # Against the attitude at the sample's own time, moving at 29 deg/s, so the gyro's sign counts
    # too: with it wrong the filter would trail by many degrees.
    moved_s = slot["sample_time"] + 0.002 - 1000.005
    assert values["roll_rad"] == pytest.approx(roll_rate * moved_s, abs=0.006), sign
    assert values["pitch_rad"] == pytest.approx(pitch_rate * moved_s, abs=0.006), sign
    assert values["gyro_rad_s"] == pytest.approx([roll_rate, pitch_rate, 0.0], abs=1e-9)


def test_the_mounts_direction_words_mean_what_they_say():
    assert nominal_rotation("front", "up") == pytest.approx(FLAT)
    assert nominal_rotation("right", "back", nose_down_deg=25.0) == pytest.approx(CAMERA)


def test_it_publishes_at_50_hz():
    rig = Rig(levelled(FLAT))
    stamps = set()
    for _ in range(400):
        rig.feed()
        stamps.add(rig.slots.snapshot()["zed"]["sample_time"])
    assert len(stamps - {None}) == pytest.approx(100, abs=1)


@pytest.mark.parametrize("nominal", [FLAT, CAMERA], ids=["flat", "camera"])
def test_the_level_step_recovers_how_the_sensor_really_sits(tmp_path, nominal):
    true = nominal_rotation("front", "up", nose_down_deg=3.0) @ nominal  # 3 deg off its nominal
    offset = np.array([0.01, -0.02, 0.005])
    front_up, left_up = 1.5, -2.0  # the body isn't level either: the level's readings say so
    roll, pitch = imu_level.body_roll_pitch(front_up, left_up)
    assert roll < 0 < -pitch
    accel = np.tile(true.T @ imu_source.rest_accel(roll, pitch), (100, 1))
    level = imu_level.solve_level(nominal, np.tile(offset, (100, 1)), accel, front_up, left_up)
    path = tmp_path / "imu_mount.json"
    imu_level.write_record(path, "zed", {"nominal": nominal.tolist(), "level": json.loads(json.dumps(level))})
    rig = Rig(imu_source.load_mount("zed", path))
    for _ in range(10):
        rig.now += 0.005
        rig.next = RawSample(rig.now, tuple(offset), tuple(true.T @ imu_source.rest_accel(roll, pitch)))
        rig.reader.poll()
    slot = rig.slot()
    assert slot["valid"]
    assert [slot["values"]["roll_rad"], slot["values"]["pitch_rad"]] == pytest.approx([roll, pitch], abs=1e-6)
    assert slot["values"]["gyro_rad_s"] == pytest.approx([0.0] * 3, abs=1e-9)


def test_the_level_step_refuses_a_moving_sensor_and_a_wrong_nominal():
    still, down = np.zeros((100, 3)), np.tile(FLAT.T @ imu_source.rest_accel(0.0, 0.0), (100, 1))
    moving = still.copy()
    moving[50] = [0.0, 0.1, 0.0]
    with pytest.raises(ValueError, match="moved"):
        imu_level.solve_level(FLAT, moving, down, 0.0, 0.0)
    with pytest.raises(ValueError, match="nominal direction"):
        imu_level.solve_level(nominal_rotation("front", "up", 15.0), still, down, 0.0, 0.0)


def _repeat(rig):  # a frozen sensor: the same reading, polled on
    for _ in range(31):
        rig.now += 0.005
        rig.reader.poll()


def _blocked(rig):  # a read that never returns: nothing polls
    rig.now += 0.151


def _zeroed(rig):  # an answer with no data in it: as roll and pitch it would be a level body
    rig.now += 0.005
    rig.next = RawSample(rig.now, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    rig.reader.poll()


def _failed(rig):
    rig.next = SensorError("no answer")
    rig.reader.poll()


@pytest.mark.parametrize(
    "case, reason",
    [
        (_repeat, "stale"),
        (_blocked, "stale"),
        (_failed, "no answer"),
        (_zeroed, "reads zero"),
        (lambda rig: rig.feed(age=-0.006), "stamped"),
        (lambda rig: rig.feed(age=3600.0), "stamped"),
    ],
    ids=["repeating", "blocked", "failed", "zeroed", "ahead", "another-clock"],
)
def test_a_missing_or_frozen_reading_is_invalid_and_a_good_one_brings_it_back(case, reason):
    rig = Rig(levelled(FLAT))
    for _ in range(10):
        rig.feed()
    assert rig.slot()["valid"]
    case(rig)
    slot = rig.slot()
    assert not slot["valid"] and reason in slot["reason"]
    for _ in range(10):
        rig.feed()
    assert rig.slot()["valid"]


def test_the_age_limits_are_the_contracts():
    from firmware.stm.obs_contract import load_contract

    stale = load_contract()["stale_s"]
    assert (imu_slots.STALE_AFTER_S, imu_slots.AHEAD_S) == (stale["imu"], stale["imu_ahead"])
    slot = {**imu_slots.empty_slot(), "valid": True, "reason": None, "sample_time": 10.0}
    assert imu_slots.judge(slot, 10.149)["valid"] and imu_slots.judge(slot, 9.996)["valid"]
    assert not imu_slots.judge(slot, 10.151)["valid"] and not imu_slots.judge(slot, 9.994)["valid"]


def test_no_mount_and_not_levelled_stay_invalid(tmp_path):
    path = tmp_path / "imu_mount.json"
    rig = Rig(imu_source.load_mount("zed", path))
    for _ in range(10):
        rig.feed()
    slot = rig.slot()
    assert (slot["valid"], slot["values"], slot["reason"]) == (False, None, "no mount recorded")
    assert slot["raw"]["accel_m_s2"] == pytest.approx([0.0, 0.0, imu_source.GRAVITY])  # the level step reads this

    imu_level.write_record(path, "zed", {"nominal": FLAT.tolist(), "level": {"correction": np.eye(3).tolist(), "gyro_offset_rad_s": [0, 0, 0]}})
    assert imu_source.load_mount("zed", path).levelled
    assert imu_level.main(["--file", str(path), "nominal", "zed", "--x", "front", "--z", "up"]) == 0
    rig = Rig(imu_source.load_mount("zed", path))  # a new nominal direction cleared the old level step
    for _ in range(10):
        rig.feed(roll=0.1)
    slot = rig.slot()
    assert (slot["valid"], slot["reason"]) == (False, "not levelled")
    assert slot["values"]["roll_rad"] == pytest.approx(0.1)  # shown, for the tip check

    path.write_text("{}")
    assert imu_source.load_mount("zed", path).reason == "no mount recorded"


def test_the_filter_starts_afresh_after_a_gap():
    rig = Rig(levelled(FLAT))
    for _ in range(100):
        rig.feed(roll=0.0)
    rig.now += 0.5
    for _ in range(5):
        rig.feed(roll=0.3)  # the body moved while nothing was read
    assert rig.slot()["values"]["roll_rad"] == pytest.approx(0.3, abs=1e-6)


def test_the_run_log_keeps_every_sample_and_each_failure(tmp_path):
    log = run_log.open_run_log(tmp_path)
    rig = Rig(levelled(FLAT), log)
    published = {}

    def feed(times):
        for _ in range(times):
            rig.feed(roll=0.1)
            slot = rig.slots.snapshot()["zed"]
            if slot["valid"]:
                published[slot["sample_time"]] = slot["values"]

    feed(20)
    _repeat(rig)  # frozen
    rig.now += 1.0
    feed(300)  # back
    rig.now += 1.3  # a read that blocked, then returned
    feed(220)
    for _ in range(300):  # fails for good within a second of that: logged once the second is up
        rig.now += 0.005
        _failed(rig)
    log.close()

    text = (log.dir / "frames.log").read_text().splitlines()
    rows = [run_log_reader.decode(run_log_reader.parse_frame_line(line)) for line in text]
    assert all(row.bus == "imu" and row.fields["valid"] and row.fields["frame"] == "body" for row in rows)
    assert [row.fields["sample_time"] for row in rows] == list(published)
    values = published[rows[-1].fields["sample_time"]]
    assert rows[-1].fields["values"]["roll_rad"] == pytest.approx(values["roll_rad"], abs=1e-6)
    assert rows[-1].fields["values"]["accel_m_s2"] == pytest.approx(values["accel_m_s2"], abs=1e-5)
    events = [json.loads(line) for line in (log.dir / "events.jsonl").read_text().splitlines()]
    imu = [(e["slot"], e["what"], e["reason"]) for e in events if e["kind"] == "imu"]
    assert imu == [
        ("zed", "failed", "stale"),
        ("zed", "recovered", None),
        ("zed", "failed", "stale"),
        ("zed", "recovered", None),
        ("zed", "failed", "no answer"),
    ]
