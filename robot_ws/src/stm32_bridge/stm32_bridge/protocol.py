"""Serial protocol between the Raspberry Pi and the STM32 (NUCLEO-F303RE) firmware.

Plain Python (no ROS) so it can be unit-tested and reused by tools.
The firmware side is stm32_firmware/Core/Src/link.c — keep both in step.

Frame:  0xAA 0x55 <type> <len> <payload[len]> <crc8>
        crc8 = CRC-8, polynomial 0x07, init 0, over type + len + payload. Little-endian.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass
from typing import Iterator, Optional, Tuple

# Pi -> STM32
CMD_VEL = 0x01          # int16 left, right: wheel speed in mrad/s (only with encoders)
CMD_PWM = 0x02          # int16 left, right: motor duty in permille (-1000..1000)
CMD_ESTOP_RESET = 0x03
CMD_SET_PID = 0x04      # float kp, ki, kf
CMD_ESTOP = 0x05
CMD_PING = 0x06
# STM32 -> Pi
MSG_STATE = 0x81
MSG_INFO = 0x82

FLAG_ESTOP_LATCHED = 1 << 0
FLAG_ESTOP_PIN = 1 << 1
FLAG_CMD_TIMEOUT = 1 << 2
FLAG_MODE_PWM = 1 << 3
FLAG_HSE_FAIL = 1 << 4
FLAG_WDG_RESET = 1 << 5
FLAG_OBSTACLE = 1 << 6
FLAG_OPEN_LOOP = 1 << 7
FLAG_NAMES = ["ESTOP_LATCHED", "ESTOP_PIN", "CMD_TIMEOUT", "MODE_PWM",
              "HSE_FAIL", "WDG_RESET", "OBSTACLE", "OPEN_LOOP"]

RANGE_UNKNOWN = 0xFFFF
RANGE_FAR = 0xFFFE
MAX_PAYLOAD = 32


def crc8(data: bytes) -> int:
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c


def encode(msg_type: int, payload: bytes = b"") -> bytes:
    body = bytes([msg_type, len(payload)]) + payload
    return b"\xAA\x55" + body + bytes([crc8(body)])


def _clamp16(v: float) -> int:
    return max(-32768, min(32767, int(round(v))))


def pwm(left: float, right: float) -> bytes:
    """Duty -1..1 per side."""
    return encode(CMD_PWM, struct.pack("<hh", _clamp16(left * 1000), _clamp16(right * 1000)))


def vel(left_radps: float, right_radps: float) -> bytes:
    return encode(CMD_VEL, struct.pack("<hh", _clamp16(left_radps * 1000), _clamp16(right_radps * 1000)))


def estop() -> bytes:
    return encode(CMD_ESTOP)


def estop_reset() -> bytes:
    return encode(CMD_ESTOP_RESET)


def ping() -> bytes:
    return encode(CMD_PING)


@dataclass
class State:
    ms: int
    ticks_left: int
    ticks_right: int
    vel_left: float      # rad/s (0 without encoders)
    vel_right: float
    duty_left: float     # -1..1, what the motors actually get
    duty_right: float
    flags: int
    range_m: Optional[float]   # None = no reading, inf = nothing in range

    def has(self, flag: int) -> bool:
        return bool(self.flags & flag)

    def flag_names(self):
        return [n for i, n in enumerate(FLAG_NAMES) if self.flags >> i & 1]


@dataclass
class Info:
    version: str
    control_hz: int
    cpr: float
    kp: float
    ki: float
    kf: float
    boot_flags: int


def decode(msg_type: int, p: bytes):
    if msg_type == MSG_STATE and len(p) >= 21:
        ms, tl, tr, vl, vr, dl, dr, fl = struct.unpack_from("<IiihhhhB", p)
        rng = struct.unpack_from("<H", p, 21)[0] if len(p) >= 23 else RANGE_UNKNOWN
        range_m = None if rng == RANGE_UNKNOWN else (float("inf") if rng == RANGE_FAR else rng / 1000.0)
        return State(ms, tl, tr, vl / 1000, vr / 1000, dl / 1000, dr / 1000, fl, range_m)
    if msg_type == MSG_INFO and len(p) >= 21:
        maj, mnr, hz, cpr, kp, ki, kf, bf = struct.unpack_from("<BBHffffB", p)
        return Info(f"{maj}.{mnr}", hz, cpr, kp, ki, kf, bf)
    return None


class Parser:
    """Feed raw bytes, get (type, payload) for every frame with a valid CRC."""

    def __init__(self):
        self.buf = bytearray()
        self.bad_frames = 0

    def feed(self, data: bytes) -> Iterator[Tuple[int, bytes]]:
        self.buf += data
        while True:
            i = self.buf.find(b"\xAA\x55")
            if i < 0:
                del self.buf[:-1]          # keep a possible half sync byte
                return
            if i:
                del self.buf[:i]
            if len(self.buf) < 5:
                return
            n = self.buf[3]
            if n > MAX_PAYLOAD:
                del self.buf[:2]
                self.bad_frames += 1
                continue
            if len(self.buf) < 5 + n:
                return
            body = bytes(self.buf[2:4 + n])
            if crc8(body) == self.buf[4 + n]:
                del self.buf[:5 + n]
                yield body[0], body[2:]
            else:
                del self.buf[:2]
                self.bad_frames += 1
