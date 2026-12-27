#!/usr/bin/env python3
"""Check the STM32 motor controller without ROS (stop the robot's launch first: it holds the port).

    python3 scripts/stm32_check.py                  # status only, nothing moves (5 s)
    python3 scripts/stm32_check.py --watch 20       # status for 20 s: press the red button, wave at the ultrasonic
    python3 scripts/stm32_check.py --motors         # WHEELS OFF THE GROUND: each side fwd/back, 2 s each
    python3 scripts/stm32_check.py --motors --duty 0.4
    python3 scripts/stm32_check.py --reset          # clear a latched E-stop

The motor test prints the speed-sensor counts for every step: about 40 counts per wheel turn.
"""
import argparse
import os
import sys
import time

import serial

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "robot_ws", "src", "stm32_bridge"))
from stm32_bridge import protocol as P  # noqa: E402


class Link:
    def __init__(self, port):
        self.s = serial.Serial(port, 115200, timeout=0.02)
        self.parser = P.Parser()
        self.state = None
        self.info = None

    def send(self, frame):
        self.s.write(frame)

    def poll(self):
        for t, p in self.parser.feed(self.s.read(256)):
            m = P.decode(t, p)
            if isinstance(m, P.State):
                self.state = m
            elif isinstance(m, P.Info):
                self.info = m


def fmt_range(r):
    if r is None:
        return "no reading"
    return "nothing in range" if r == float("inf") else f"{r * 100:.0f} cm"


def show(st):
    return (f"ticks L {st.ticks_left:6d}  R {st.ticks_right:6d} | duty L {st.duty_left:+.2f} R {st.duty_right:+.2f} | "
            f"ultrasonic {fmt_range(st.range_m):>16} | {','.join(st.flag_names()) or 'OK'}")


def run_for(link, seconds, frame=None, every=0.05, printer=None):
    end = time.time() + seconds
    nxt = 0.0
    while time.time() < end:
        if frame is not None and time.time() >= nxt:
            link.send(frame)
            nxt = time.time() + every
        link.poll()
        if printer:
            printer()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/stm32" if os.path.exists("/dev/stm32") else "/dev/ttyACM0")
    ap.add_argument("--watch", type=float, default=5.0)
    ap.add_argument("--motors", action="store_true")
    ap.add_argument("--duty", type=float, default=0.5, help="0..1 of the firmware's (already capped) range")
    ap.add_argument("--step", type=float, default=2.0, help="seconds per motor step")
    ap.add_argument("--reset", action="store_true")
    ap.add_argument("--hold", nargs=2, type=float, metavar=("LEFT", "RIGHT"),
                    help="hold this duty (-1..1, capped by the firmware) for --watch seconds, e.g. to measure voltages")
    a = ap.parse_args()

    try:
        link = Link(a.port)
    except serial.SerialException as e:
        sys.exit(f"Can't open {a.port}: {e}\n(is the robot's ROS launch still running? it holds the port)")

    link.send(P.ping())
    run_for(link, 1.0)
    if link.info:
        i = link.info
        print(f"STM32 firmware {i.version}, control {i.control_hz} Hz, {i.cpr:.0f} counts/turn")
    else:
        print("no INFO reply (old firmware?)")
    if link.state is None:
        sys.exit("No state messages from the STM32: check the USB cable / that the board is running.")
    print("now:", show(link.state))

    if a.reset:
        link.send(P.estop_reset())
        run_for(link, 0.5)
        print("after reset:", show(link.state))

    if a.hold:
        l, r = a.hold
        print(f"holding duty L {l:+.2f} R {r:+.2f} for {a.watch:.0f} s (Ctrl+C stops the motors) ...")
        try:
            end, last = time.time() + a.watch, 0.0
            while time.time() < end:
                run_for(link, 0.5, frame=P.pwm(l, r))
                print("  ", show(link.state))
        finally:
            for _ in range(5):
                link.send(P.pwm(0, 0))
                time.sleep(0.02)
        print("done, motors stopped.")
        return

    if not a.motors:
        print(f"watching for {a.watch:.0f} s (press the red button, put a hand in front of the ultrasonic) ...")
        last = {"t": 0, "line": ""}

        def printer():
            line = show(link.state)
            if line != last["line"] and time.time() - last["t"] > 0.3:
                print("  ", line)
                last.update(t=time.time(), line=line)
        run_for(link, a.watch, printer=printer)
        return

    if link.state.has(P.FLAG_ESTOP_LATCHED) or link.state.has(P.FLAG_ESTOP_PIN):
        sys.exit("E-stop is active: release the red button and run with --reset first.")

    d = max(0.0, min(1.0, a.duty))
    steps = [("LEFT forward", d, 0), ("LEFT backward", -d, 0), ("RIGHT forward", 0, d), ("RIGHT backward", 0, -d),
             ("BOTH forward", d, d)]
    print(f"motor test at duty {d:.2f}, {a.step:.0f} s per step. Ctrl+C stops the motors.")
    try:
        for name, l, r in steps:
            t0l, t0r = link.state.ticks_left, link.state.ticks_right
            run_for(link, a.step, frame=P.pwm(l, r))
            st = link.state
            dl, dr = st.ticks_left - t0l, st.ticks_right - t0r
            cpr = link.info.cpr if link.info else 40
            print(f"  {name:15s} counts L {dl:5d} ({dl / cpr / a.step:4.1f} turns/s)  "
                  f"R {dr:5d} ({dr / cpr / a.step:4.1f} turns/s)   duty seen L {st.duty_left:+.2f} R {st.duty_right:+.2f}"
                  f"   {','.join(st.flag_names()) or ''}")
            run_for(link, 0.8, frame=P.pwm(0, 0))
    finally:
        for _ in range(5):
            link.send(P.pwm(0, 0))
            time.sleep(0.02)
    print("done, motors stopped.")


if __name__ == "__main__":
    main()
