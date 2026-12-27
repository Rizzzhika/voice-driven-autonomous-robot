#!/usr/bin/env python3
"""Talk to the STM32 motor controller over its USB serial port.

Run on your PC or the Raspberry Pi (needs pyserial). Keep the wheels OFF the ground.

  python3 link_test.py                     # ping + watch state for 3 s
  python3 link_test.py --reset             # clear a latched E-stop
  python3 link_test.py --vel 3 3 --time 2  # both wheels at 3 rad/s for 2 s
  python3 link_test.py --pwm 0.3 -0.3      # open-loop duty (good first motor test)
  python3 link_test.py --pid 0.05 0.4 0.066
  python3 link_test.py --estop             # software E-stop
"""
import argparse
import struct
import time

import serial

FLAGS = ["ESTOP_LATCHED", "ESTOP_PIN", "CMD_TIMEOUT", "MODE_PWM", "HSE_FAIL", "WDG_RESET", "OBSTACLE", "OPEN_LOOP"]


def crc8(data: bytes) -> int:
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c


def frame(t: int, payload: bytes = b"") -> bytes:
    body = bytes([t, len(payload)]) + payload
    return b"\xAA\x55" + body + bytes([crc8(body)])


class Link:
    def __init__(self, port, baud=115200):
        self.s = serial.Serial(port, baud, timeout=0.02)
        time.sleep(0.05)
        self.s.reset_input_buffer()      # drop stale frames buffered by the OS
        self.buf = bytearray()

    def send(self, t, payload=b""):
        self.s.write(frame(t, payload))

    def frames(self):
        self.buf += self.s.read(256)
        while True:
            i = self.buf.find(b"\xAA\x55")
            if i < 0 or len(self.buf) < i + 5:
                return
            t, n = self.buf[i + 2], self.buf[i + 3]
            if len(self.buf) < i + 5 + n:
                return
            body = bytes(self.buf[i + 2:i + 4 + n])
            ok = crc8(body) == self.buf[i + 4 + n]
            del self.buf[:i + (5 + n if ok else 2)]
            if ok:
                yield t, body[2:]


def show(t, p):
    if t == 0x81:
        ms, tl, tr, vl, vr, dl, dr, fl, rng = struct.unpack("<IiihhhhBH", p)
        flags = ",".join(f for i, f in enumerate(FLAGS) if fl >> i & 1) or "OK"
        rs = "  -- " if rng == 0xFFFF else ("  far" if rng == 0xFFFE else f"{rng/10:5.1f}")
        print(f"{ms:8d} ms  ticks L{tl:8d} R{tr:8d}  vel L{vl/1000:6.2f} R{vr/1000:6.2f} rad/s"
              f"  duty L{dl/10:5.1f}% R{dr/10:5.1f}%  range {rs} cm  [{flags}]")
    elif t == 0x82:
        maj, mnr, hz, cpr, kp, ki, kf, bf = struct.unpack("<BBHffffB", p)
        print(f"INFO fw {maj}.{mnr}  loop {hz} Hz  CPR {cpr:.0f}  kp {kp:.3f} ki {ki:.3f} kf {kf:.4f}"
              f"  boot_flags {bf:#04x}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--time", type=float, default=3.0)
    ap.add_argument("--vel", nargs=2, type=float, metavar=("L", "R"), help="rad/s")
    ap.add_argument("--pwm", nargs=2, type=float, metavar=("L", "R"), help="duty -1..1")
    ap.add_argument("--pid", nargs=3, type=float, metavar=("KP", "KI", "KF"))
    ap.add_argument("--reset", action="store_true")
    ap.add_argument("--estop", action="store_true")
    a = ap.parse_args()

    link = Link(a.port)
    link.send(0x06)
    if a.reset:
        link.send(0x03)
    if a.estop:
        link.send(0x05)
    if a.pid:
        link.send(0x04, struct.pack("<fff", *a.pid))

    end = time.time() + a.time
    last_cmd = 0.0
    try:
        while time.time() < end:
            if time.time() - last_cmd > 0.05:        # 20 Hz keep-alive
                if a.vel:
                    link.send(0x01, struct.pack("<hh", *(int(v * 1000) for v in a.vel)))
                elif a.pwm:
                    link.send(0x02, struct.pack("<hh", *(int(v * 1000) for v in a.pwm)))
                last_cmd = time.time()
            for t, p in link.frames():
                show(t, p)
    finally:
        link.send(0x01, struct.pack("<hh", 0, 0))   # always leave it stopped


if __name__ == "__main__":
    main()
