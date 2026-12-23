"""P2b: the separate IMU's chip: units and signs, repeats, and a chip that loses power.

A fake chip and a fake clock, called directly: no bus, no thread, no wait."""

from __future__ import annotations

import pytest

np = pytest.importorskip("numpy")

from firmware.stm import imu_slots, imu_source  # noqa: E402
from firmware.stm.imu_source import SensorError  # noqa: E402
from hal.server.jetson.lsm6dso_imu_source import Lsm6dsoSensor  # noqa: E402

AT_REST = bytes([0x03, 0, 0, 0] + [0] * 6 + [0, 0, 0, 0, 0x02, 0x10])  # z 0x1002 = 4098: 1 g


class _Chip:
    """An LSM6DSO's registers on a bus. Asleep (no new sample) until its settings are written."""

    def __init__(self):
        self.now = 1000.0
        self.address, self.chip_id = 0x6B, 0x6C
        self.connected = True
        self.transfer_s = 0.0
        self.sample = AT_REST
        self.writes = []
        self.power_on()

    def power_on(self):
        self.settings = {0x10: 0x00, 0x11: 0x00, 0x12: 0x04}  # the chip's defaults

    def _answer(self, address):
        if not self.connected or address != self.address:
            raise OSError(121, "Remote I/O error")

    def write(self, address, register, value):
        self._answer(address)
        self.writes.append((register, value))
        self.settings[register] = value

    def read(self, address, register, count):
        self._answer(address)
        if register == 0x0F:
            return bytes([self.chip_id])
        if register in self.settings:
            return bytes([self.settings[register]])
        assert (register, count) == (0x1E, 16)
        self.now += self.transfer_s
        awake = self.settings == {0x10: 0x6C, 0x11: 0x64, 0x12: 0x44}
        return self.sample if awake else bytes(16)


def _awake(chip):
    sensor = Lsm6dsoSensor(chip, clock=lambda: chip.now)
    assert sensor.read() is None  # just set up: its first readings are thrown away
    chip.now += 0.09
    assert sensor.read() is None
    chip.now += 0.02
    return sensor


@pytest.mark.parametrize("address", [0x6B, 0x6A])
def test_known_bytes_read_in_rad_s_and_m_s2_with_their_signs(address):
    chip = _Chip()
    chip.address = address
    sensor = _awake(chip)
    chip.sample = bytes([0x03, 0xAA, 0x34, 0x12]) + bytes(
        [0xE8, 0x03, 0x18, 0xFC, 0x00, 0x80]  # gyro 1000, -1000, -32768: 17.5, -17.5, -573.44 deg/s
        + [0x01, 0x08, 0xFE, 0xEF, 0xFF, 0x7F]  # acceleration 2049, -4098, 32767: 0.5, -1.0, 7.995 g
    )
    chip.transfer_s, before = 0.03, chip.now
    sample = sensor.read()
    assert sample.t == before  # a read that pauses makes it look older, never newer
    assert sample.gyro_rad_s == pytest.approx((0.305433, -0.305433, -10.008416), abs=1e-5)
    assert sample.accel_m_s2 == pytest.approx((4.9030, -9.8060, 78.4064), abs=2e-3)


@pytest.mark.parametrize("flags", [0x00, 0x01, 0x02])
def test_a_reading_the_chip_doesnt_flag_as_new_is_not_a_sample(flags):
    chip = _Chip()
    sensor = _awake(chip)
    assert sensor.read() is not None
    chip.sample = bytes([flags]) + AT_REST[1:]
    chip.now += 0.005
    assert sensor.read() is None
    chip.now += 0.2
    with pytest.raises(SensorError, match="no new sample"):
        sensor.read()


@pytest.mark.parametrize("fault", ["unplugged", "unplugged mid-read", "power lost between two reads"])
def test_a_chip_back_at_its_default_settings_is_set_up_again_before_it_reads_valid(fault):
    chip = _Chip()
    slots = imu_slots.ImuSlots()
    level = imu_source.Mount(rotation=np.eye(3), gyro_offset=np.zeros(3), levelled=True)
    reader = imu_source.ImuReader("separate", Lsm6dsoSensor(chip, clock=lambda: chip.now), slots, level, clock=lambda: chip.now)

    def poll(seconds):
        """Poll for this long; when the slot first read valid, as seconds from the start, or None."""
        start, valid_at = chip.now, None
        while chip.now < start + seconds:
            chip.now += 0.005
            reader.poll()
            if imu_slots.judge(slots.snapshot()["separate"], chip.now)["valid"] and valid_at is None:
                valid_at = chip.now - start
        return valid_at

    assert poll(0.5) is not None
    chip.power_on()
    chip.writes.clear()
    if fault == "unplugged":
        chip.connected = False
        assert poll(0.01) is None and poll(3.0) is None  # invalid at the first failed read
        assert chip.writes == []
        chip.connected = True
    elif fault == "unplugged mid-read":
        chip.settings = {0x10: 0x6C, 0x11: 0x64, 0x12: 0x44}
        chip.sample = AT_REST[:8] + b"\xff" * 8
        assert poll(0.01) is None
        chip.sample = AT_REST
        chip.power_on()
    else:
        poll(0.155)  # it answers, so only the age limit can tell
        assert poll(0.05) is None
    # Never valid without its settings: they are written once, then its first readings are thrown away.
    assert 0.1 < poll(1.5) < 1.2
    assert chip.writes == [(0x12, 0x44), (0x10, 0x6C), (0x11, 0x64)]


def test_another_chip_at_the_address_is_never_written_to():
    chip = _Chip()
    chip.chip_id = 0x71
    sensor = Lsm6dsoSensor(chip, clock=lambda: chip.now)
    for _ in range(400):
        with pytest.raises(SensorError, match="another chip, ID 0x71"):
            sensor.read()
        chip.now += 0.005
    assert chip.writes == []
