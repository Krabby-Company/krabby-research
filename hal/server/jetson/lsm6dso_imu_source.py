"""The separate IMU, an LSM6DSO on the Orin's I2C (P2b), for ``firmware.stm.imu_source.ImuReader``.

The chip runs as the Arduino's adapter sets it (``firmware/arduino/src/imu/``): 416 Hz, +-8 g,
+-500 deg/s. Only a sample it flags as new counts. A chip that lost power answers again asleep, with its
default settings, so any error, or no new sample for 0.15 s, sets it up again, at most once a second.
Linux's i2c-dev and the standard library only.
"""

from __future__ import annotations

import ctypes
import fcntl
import math
import struct
import time
from typing import Any, Callable, Protocol

from firmware.stm.imu_slots import STALE_AFTER_S
from firmware.stm.imu_source import GRAVITY, RawSample, SensorError

ADDRESSES = (0x6B, 0x6A)  # 0x6A when the board's address jumper is cut
WHO_AM_I, CHIP_ID = 0x0F, 0x6C
SETTINGS = (
    (0x12, 0x44),  # CTRL3_C: a value's two bytes change together, register addresses count up
    (0x10, 0x6C),  # CTRL1_XL: 416 Hz, +-8 g
    (0x11, 0x64),  # CTRL2_G: 416 Hz, +-500 deg/s
)
STATUS = 0x1E  # then one reserved byte, temperature, gyro XYZ, acceleration XYZ (int16, low byte first)
BURST = 16
NEW_SAMPLE = 0x03  # STATUS: new acceleration and new gyro
RAD_S_PER_LSB = math.radians(0.0175)
M_S2_PER_LSB = 0.000244 * GRAVITY

SETTLE_S = 0.1  # after waking, the gyro's first readings are off
RETRY_S = 1.0


class Bus(Protocol):
    def read(self, address: int, register: int, count: int) -> bytes: ...

    def write(self, address: int, register: int, value: int) -> None: ...


class _Msg(ctypes.Structure):  # struct i2c_msg, linux/i2c.h
    _fields_ = [
        ("addr", ctypes.c_uint16),
        ("flags", ctypes.c_uint16),
        ("len", ctypes.c_uint16),
        ("buf", ctypes.POINTER(ctypes.c_uint8)),
    ]


class _Transfer(ctypes.Structure):  # struct i2c_rdwr_ioctl_data, linux/i2c-dev.h
    _fields_ = [("msgs", ctypes.POINTER(_Msg)), ("nmsgs", ctypes.c_uint32)]


class I2cBus:
    """Registers on ``/dev/i2c-<number>``, opened at the first use. Raises ``OSError``."""

    _RDWR = 0x0707  # I2C_RDWR
    _M_RD = 0x0001  # I2C_M_RD

    def __init__(self, number: int) -> None:
        self._path = f"/dev/i2c-{number}"
        self._file: Any = None

    def read(self, address: int, register: int, count: int) -> bytes:
        which, data = (ctypes.c_uint8 * 1)(register), (ctypes.c_uint8 * count)()
        self._transfer(_Msg(address, 0, 1, which), _Msg(address, self._M_RD, count, data))
        return bytes(data)

    def write(self, address: int, register: int, value: int) -> None:
        self._transfer(_Msg(address, 0, 2, (ctypes.c_uint8 * 2)(register, value)))

    def _transfer(self, *msgs: _Msg) -> None:
        if self._file is None:
            self._file = open(self._path, "r+b", buffering=0)
        fcntl.ioctl(self._file, self._RDWR, _Transfer((_Msg * len(msgs))(*msgs), len(msgs)))


class Lsm6dsoSensor:
    """The chip's newest reading, in the axes printed on its board."""

    def __init__(self, bus: Bus, *, clock: Callable[[], float] = time.monotonic) -> None:
        self._bus = bus
        self._clock = clock
        self._address: int | None = None  # None: to be set up
        self._error = ""
        self._retry_at = -math.inf
        self._settled_at = 0.0
        self._last_new = 0.0

    def read(self) -> RawSample | None:
        if self._address is None:
            self._set_up()
        # Before the transfer: a pause during it then makes the sample look older, never ahead of now.
        now = self._clock()
        if now < self._settled_at:
            return None
        try:
            data = self._bus.read(self._address, STATUS, BURST)
        except OSError as exc:
            raise self._lost(f"I2C read failed: {exc}") from exc
        if data[-6:] == b"\xff" * 6:
            raise self._lost("I2C read all ones")  # unplugged mid-read: it would pass for a tiny acceleration
        if data[0] & NEW_SAMPLE != NEW_SAMPLE:
            if now - self._last_new > STALE_AFTER_S:
                raise self._lost("no new sample from the chip")
            return None
        self._last_new = now
        gx, gy, gz, ax, ay, az = struct.unpack_from("<6h", data, 4)
        return RawSample(
            now,
            (gx * RAD_S_PER_LSB, gy * RAD_S_PER_LSB, gz * RAD_S_PER_LSB),
            (ax * M_S2_PER_LSB, ay * M_S2_PER_LSB, az * M_S2_PER_LSB),
        )

    def _lost(self, reason: str) -> SensorError:
        self._address, self._error = None, reason
        return SensorError(reason)

    def _set_up(self) -> None:
        now = self._clock()
        if now < self._retry_at:
            raise SensorError(self._error)
        self._retry_at = now + RETRY_S
        try:
            address = self._find()
            for register, value in SETTINGS:
                self._bus.write(address, register, value)
            for register, value in SETTINGS:
                got = self._bus.read(address, register, 1)[0]
                if got != value:
                    raise self._lost(f"register 0x{register:02x} reads 0x{got:02x} after writing 0x{value:02x}")
        except OSError as exc:
            raise self._lost(f"I2C set-up failed: {exc}") from exc
        self._address = address
        self._settled_at = self._last_new = self._clock() + SETTLE_S

    def _find(self) -> int:
        """The chip's address. Its ID is read before anything is written: another device may answer."""
        seen = []
        for address in ADDRESSES:
            try:
                chip = self._bus.read(address, WHO_AM_I, 1)[0]
            except OSError as exc:
                seen.append(f"0x{address:02x}: {exc}")
                continue
            if chip == CHIP_ID:
                return address
            seen.append(f"0x{address:02x}: another chip, ID 0x{chip:02x}")
        raise self._lost(f"no LSM6DSO ({'; '.join(seen)})")
