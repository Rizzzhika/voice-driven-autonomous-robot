#!/usr/bin/env python3
"""Check the RPLIDAR A2 without ROS: finds the port and baud rate, prints model + health,
spins the motor and counts scan points for a few seconds.

    python3 scripts/lidar_check.py                 # auto: /dev/rplidar or /dev/ttyUSB0, tries both baud rates
    python3 scripts/lidar_check.py --port /dev/ttyUSB1 --time 10

Needs pyserial (sudo apt install python3-serial) and permission on the port (group dialout).
The adapter's baud switch must match: 115200 = A2M8, 256000 = A2M12. This script tries both.
"""
import argparse
import math
import os
import struct
import sys
import time

import serial

SYNC = b"\xa5\x5a"


def request(s, cmd):
    s.write(bytes([0xA5, cmd]))


def read_descriptor(s, timeout=1.0):
    end = time.time() + timeout
    buf = b""
    while time.time() < end:
        buf += s.read(7 - len(buf)) if len(buf) < 7 else b""
        i = buf.find(SYNC)
        if i > 0:
            buf = buf[i:]
        if len(buf) >= 7 and buf.startswith(SYNC):
            size = int.from_bytes(buf[2:6], "little") & 0x3FFFFFFF
            return size, buf[6]
    return None, None


def stop(s):
    request(s, 0x25)
    time.sleep(0.05)
    s.reset_input_buffer()


def get_info(s):
    stop(s)
    request(s, 0x50)
    size, dtype = read_descriptor(s)
    if size != 20 or dtype != 0x04:
        return None
    d = s.read(20)
    if len(d) != 20:
        return None
    return {"model": d[0], "firmware": f"{d[2]}.{d[1]:02d}", "hardware": d[3], "serial": d[4:].hex().upper()}


def get_health(s):
    request(s, 0x52)
    size, dtype = read_descriptor(s)
    if size != 3:
        return None
    d = s.read(3)
    status = {0: "Good", 1: "Warning", 2: "ERROR"}.get(d[0], str(d[0]))
    return status, int.from_bytes(d[1:3], "little")


def set_motor_pwm(s, pwm):
    """SET_MOTOR_PWM (0xF0): A2M12 and newer drive their motor from this, older ones ignore it."""
    pkt = bytes([0xA5, 0xF0, 2]) + struct.pack("<H", pwm)
    c = 0
    for b in pkt:
        c ^= b
    s.write(pkt + bytes([c]))


def scan(s, seconds):
    s.dtr = False                       # A2 adapter: DTR low = motor enabled
    set_motor_pwm(s, 660)               # Slamtec's default A2 motor speed
    time.sleep(2.0)                     # let it spin up
    s.reset_input_buffer()
    request(s, 0x20)
    size, dtype = read_descriptor(s, 2.0)
    if size != 5:
        return None
    end = time.time() + seconds
    pts, rotations, good, nearest, buf = 0, 0, 0, None, b""
    while time.time() < end:
        buf += s.read(500)
        while len(buf) >= 5:
            b0, b1 = buf[0], buf[1]
            if ((b0 & 1) == ((b0 >> 1) & 1)) or not (b1 & 1):   # resync on bad check bits
                buf = buf[1:]
                continue
            node, buf = buf[:5], buf[5:]
            if b0 & 1:
                rotations += 1
            pts += 1
            angle = (struct.unpack_from("<H", node, 1)[0] >> 1) / 64.0
            dist_m = struct.unpack_from("<H", node, 3)[0] / 4000.0
            if dist_m > 0:
                good += 1
                if nearest is None or dist_m < nearest[0]:
                    nearest = (dist_m, angle)
    stop(s)
    set_motor_pwm(s, 0)
    s.dtr = True                        # motor OFF
    return pts, good, rotations, nearest


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="auto")
    ap.add_argument("--time", type=float, default=5.0)
    a = ap.parse_args()
    port = a.port
    if port == "auto":
        port = next((p for p in ("/dev/rplidar", "/dev/ttyUSB0", "/dev/ttyUSB1") if os.path.exists(p)), None)
        if port is None:
            sys.exit("No LiDAR port found (/dev/rplidar, /dev/ttyUSB0). Is the adapter's micro-USB plugged in?")

    for baud in (115200, 256000):
        try:
            s = serial.Serial(port, baud, timeout=0.2, dsrdtr=False)
        except serial.SerialException as e:
            sys.exit(f"Can't open {port}: {e}\n(permission? run with: sg dialout -c '...')")
        s.dtr = True                    # motor off while we talk
        time.sleep(0.1)
        info = get_info(s)
        if not info:
            s.close()
            print(f"{port} @ {baud}: no answer")
            continue
        print(f"{port} @ {baud}: RPLIDAR found")
        print(f"   model 0x{info['model']:02X}  firmware {info['firmware']}  hardware {info['hardware']}  "
              f"serial {info['serial']}")
        print(f"   => use lidar_baud:={baud}  ({'A2M8' if baud == 115200 else 'A2M12'} setting)")
        h = get_health(s)
        print(f"   health: {h[0]} (error code {h[1]})" if h else "   health: no answer")
        print(f"   spinning the motor and scanning for {a.time:.0f} s ...")
        r = scan(s, a.time)
        s.close()
        if not r:
            print("   scan did not start")
            sys.exit(1)
        pts, good, rot, nearest = r
        print(f"   {pts} points, {good} with a distance, {rot} rotations "
              f"(~{rot / a.time:.1f} Hz, {pts / a.time:.0f} points/s)")
        if nearest:
            print(f"   nearest object: {nearest[0]:.2f} m at {nearest[1]:.0f} deg")
        ok = rot > 0 and good > 100
        print("   RESULT:", "OK, the LiDAR works" if ok else "NOT OK (motor not spinning? needs more 5 V power?)")
        sys.exit(0 if ok else 1)
    sys.exit("The LiDAR did not answer at 115200 or 256000. Check the cable between the LiDAR and the adapter.")


if __name__ == "__main__":
    main()
