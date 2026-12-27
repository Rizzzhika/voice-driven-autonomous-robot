"""MPU-6050 register access and unit conversion. No ROS here, so it can be tested on its own.

GY-521 board on the Pi 4: VCC pin 1 (3.3 V), SDA pin 7 (GPIO4), SCL pin 29 (GPIO5), GND pin 9
-> I2C bus 3 (needs dtoverlay=i2c3 in /boot/firmware/config.txt), address 0x68 (0x69 if AD0 is high).
"""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass

ADDR_DEFAULT = 0x68
REG_SMPLRT_DIV = 0x19
REG_CONFIG = 0x1A
REG_GYRO_CONFIG = 0x1B
REG_ACCEL_CONFIG = 0x1C
REG_ACCEL_XOUT_H = 0x3B
REG_PWR_MGMT_1 = 0x6B
REG_WHO_AM_I = 0x75

G = 9.80665
GYRO_LSB_PER_DPS = 65.5      # +-500 deg/s range
ACCEL_LSB_PER_G = 8192.0     # +-4 g range


@dataclass
class Sample:
    ax: float  # m/s^2
    ay: float
    az: float
    gx: float  # rad/s
    gy: float
    gz: float
    temp_c: float


def decode(raw: bytes) -> Sample:
    """14 bytes from ACCEL_XOUT_H: accel xyz, temperature, gyro xyz (big-endian int16)."""
    ax, ay, az, t, gx, gy, gz = struct.unpack(">7h", bytes(raw))
    a = G / ACCEL_LSB_PER_G
    w = math.radians(1.0) / GYRO_LSB_PER_DPS
    return Sample(ax * a, ay * a, az * a, gx * w, gy * w, gz * w, t / 340.0 + 36.53)


class Mpu6050:
    def __init__(self, bus: int = 3, address: int = ADDR_DEFAULT):
        import smbus  # python3-smbus (apt)
        self.bus = smbus.SMBus(bus)
        self.addr = address

    def who_am_i(self) -> int:
        return self.bus.read_byte_data(self.addr, REG_WHO_AM_I)

    def setup(self):
        w = lambda reg, val: self.bus.write_byte_data(self.addr, reg, val)  # noqa: E731
        w(REG_PWR_MGMT_1, 0x80)          # reset
        import time
        time.sleep(0.1)
        w(REG_PWR_MGMT_1, 0x01)          # wake up, clock from the X gyro (more stable)
        w(REG_CONFIG, 0x03)              # digital low-pass ~44 Hz: cuts motor vibration
        w(REG_SMPLRT_DIV, 0x09)          # 1 kHz / (1 + 9) = 100 Hz internal rate
        w(REG_GYRO_CONFIG, 0x08)         # +-500 deg/s
        w(REG_ACCEL_CONFIG, 0x08)        # +-4 g
        time.sleep(0.05)

    def read(self) -> Sample:
        return decode(self.bus.read_i2c_block_data(self.addr, REG_ACCEL_XOUT_H, 14))

    def close(self):
        try:
            self.bus.close()
        except Exception:
            pass
