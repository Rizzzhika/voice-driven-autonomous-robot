"""Mock robot: same WebSocket/HTTP/WebRTC interface as the real Raspberry Pi.

Runs the *real* task state machine (task_manager/core.py) and Safety Supervisor
(safety_supervisor/core.py) against a simple simulated robot, so the dashboard can be
built and tested without hardware.

    python mock_robot/mock_robot.py                # navigation mode, synthetic camera
    python mock_robot/mock_robot.py --mode mapping # map is revealed as the robot drives
    python mock_robot/mock_robot.py --webcam /dev/video0

Dev endpoints (for testing the dashboard's edge cases):
    POST /mock/physical_estop?engaged=true|false   simulate the hardware e-stop
    POST /mock/estop_fail?on=true|false            make e-stop requests go unanswered
    POST /mock/add_place                           robot "sees" the Station2 AprilTag
    POST /mock/hw_fault?on=true|false              simulate a hardware safety fault (blocks reset)
    POST /mock/stm32_ack?on=true|false             make the STM32 refuse to confirm a reset
"""

from __future__ import annotations

import argparse
import asyncio
import base64
import math
import os
import sys
import time
import zlib

import numpy as np
import uvicorn

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "..", "robot_ws", "src")
for pkg in ("task_manager", "safety_supervisor", "robot_gateway"):
    sys.path.insert(0, os.path.join(SRC, pkg))

from robot_gateway.server import create_app  # noqa: E402
from robot_gateway.vision import vision_summary  # noqa: E402
from safety_supervisor.core import SafetyCore  # noqa: E402
from task_manager.core import Config, Place, TaskCore  # noqa: E402

from camera import create_camera_app  # noqa: E402
from world import ORIGIN, RES, World  # noqa: E402

SIM_HZ = 30
MAX_V, MAX_W = 0.4, 1.6        # m/s, rad/s
ACCEL, ESTOP_DECEL = 0.6, 2.5  # m/s²
NAV_RESULT_DELAY = 0.25        # how long "Nav2" takes to confirm a cancel


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class SimNav:
    """Imitates Nav2: plans with A*, follows the path, reports results later."""

    def __init__(self, sim):
        self.sim = sim
        self.token = 0
        self.goal = None       # (token, x, y, theta)
        self.path = []
        self.pending = []      # (due_time, token, result)

    def send_goal(self, x, y, theta):
        self.token += 1
        p = self.sim.pose
        path = self.sim.world.plan((p["x"], p["y"]), (x, y))
        if path is None:
            self.goal, self.path = None, []
            self.pending.append((time.monotonic() + 0.3, self.token, "failed"))
        else:
            self.goal, self.path = (self.token, x, y, theta), path
        return self.token

    def cancel_goal(self, token):
        if self.goal and self.goal[0] == token:
            self.goal, self.path = None, []
            self.pending.append((time.monotonic() + NAV_RESULT_DELAY, token, "canceled"))

    def finish(self, result):
        token = self.goal[0]
        self.goal, self.path = None, []
        self.pending.append((time.monotonic(), token, result))


class Sim:
    def __init__(self, mode: str):
        self.mode = mode
        self.world = World()
        home = self.world.places["Home"]
        self.pose = {"x": home[0], "y": home[1], "theta": home[2]}
        self.v = self.w = 0.0
        self.motor_enabled = True
        self.estop_fail = False
        self.stm32_ack = True

        self.places = {n: Place(n, x, y, th, tid) for n, (x, y, th, tid) in self.world.places.items()}
        self.places_version = 1

        self.known = np.zeros((self.world.height, self.world.width), dtype=bool)
        if mode == "navigation":
            self.known[:] = True
        self.map_version = 0
        self._map_msg = None
        self._last_map_update = 0.0
        self._update_map(force=True)

        self.nav = SimNav(self)
        self.tasks = TaskCore(self.nav, lambda: self.places, Config())
        self.safety = SafetyCore(stop_motors=self._set_motor_disabled, notify_task_manager=self.tasks.on_estop,
                                 release_motors=self._stm32_release)

    # ------------------------------------------------------------------ hooks
    def _set_motor_disabled(self, disabled: bool):
        self.motor_enabled = not disabled

    def _stm32_release(self) -> bool:
        """Simulated STM32: clears its latch and confirms (unless told not to)."""
        if not self.stm32_ack:
            return False
        self.motor_enabled = True
        return True

    # ------------------------------------------------------------------ map
    def _update_map(self, force=False):
        now = time.monotonic()
        if self.mode == "mapping":
            if not force and now - self._last_map_update < 1.0:
                return
            h, w = self.known.shape
            c = int((self.pose["x"] - ORIGIN[0]) / RES)
            r = int((self.pose["y"] - ORIGIN[1]) / RES)
            rad = int(3.5 / RES)
            yy, xx = np.ogrid[:h, :w]
            mask = (yy - r) ** 2 + (xx - c) ** 2 <= rad * rad
            if not force and not (mask & ~self.known).any():
                return
            self.known |= mask
        elif not force:
            return
        self._last_map_update = now
        grid = np.where(self.known, self.world.truth, -1).astype(np.int8)
        self.map_version += 1
        self._map_msg = {
            "type": "map", "version": self.map_version,
            "width": self.world.width, "height": self.world.height,
            "resolution": RES, "origin": {"x": ORIGIN[0], "y": ORIGIN[1]},
            "encoding": "int8-zlib-base64",
            "data": base64.b64encode(zlib.compress(grid.tobytes(), 6)).decode(),
        }

    # ------------------------------------------------------------------ physics
    def step(self, dt):
        now = time.monotonic()
        self.world.step(dt)
        v_cmd = w_cmd = 0.0
        nav = self.nav

        if nav.goal:
            _, gx, gy, gth = nav.goal
            p = self.pose
            dist = math.hypot(gx - p["x"], gy - p["y"])
            if dist < 0.08:
                err = wrap(gth - p["theta"])
                if abs(err) < 0.05:
                    nav.finish("succeeded")
                else:
                    w_cmd = max(-MAX_W, min(MAX_W, 2.5 * err))
            else:
                # pure pursuit on the planned path
                while len(nav.path) > 1 and math.hypot(nav.path[0][0] - p["x"], nav.path[0][1] - p["y"]) < 0.35:
                    nav.path.pop(0)
                tx, ty = nav.path[0]
                err = wrap(math.atan2(ty - p["y"], tx - p["x"]) - p["theta"])
                w_cmd = max(-MAX_W, min(MAX_W, 3.0 * err))
                v_cmd = MAX_V * max(0.0, math.cos(err)) ** 2 * min(1.0, dist / 0.5 + 0.2)
                ahead = (p["x"] + 0.45 * math.cos(p["theta"]), p["y"] + 0.45 * math.sin(p["theta"]))
                if self.world.blocked_by_dynamic(*ahead):
                    v_cmd = 0.0        # "Path blocked? Slow, replan, wait."

        v_cmd, w_cmd = self.safety.gate(v_cmd, w_cmd)
        if not self.motor_enabled:
            v_cmd = w_cmd = 0.0
        decel = ESTOP_DECEL if not self.motor_enabled else ACCEL
        dv = v_cmd - self.v
        lim = (ACCEL if dv > 0 else decel) * dt
        self.v += max(-lim, min(lim, dv))
        self.w += max(-4 * dt, min(4 * dt, w_cmd - self.w))
        if not self.motor_enabled:
            self.w = 0.0
        self.pose["theta"] = wrap(self.pose["theta"] + self.w * dt)
        self.pose["x"] += self.v * math.cos(self.pose["theta"]) * dt
        self.pose["y"] += self.v * math.sin(self.pose["theta"]) * dt

        speed = abs(self.v) + 0.2 * abs(self.w)
        self.safety.tick(now, speed)
        due = [p for p in nav.pending if p[0] <= now]
        nav.pending = [p for p in nav.pending if p[0] > now]
        for _, token, result in due:
            self.tasks.on_nav_result(token, result)
        self.tasks.tick(now, self.safety.motors_stopped, self.pose)
        self._update_map()

    async def run(self):
        last = time.monotonic()
        while True:
            await asyncio.sleep(1.0 / SIM_HZ)
            now = time.monotonic()
            self.step(min(0.1, now - last))  # real elapsed time, so CPU load can't slow the robot
            last = now

    # ------------------------------------------------------------------ backend API (see server.py)
    def state(self):
        snap = self.tasks.snapshot()
        path = []
        if self.nav.goal:
            path = [[round(self.pose["x"], 3), round(self.pose["y"], 3)]] + [
                [round(x, 3), round(y, 3)] for x, y in self.nav.path]
        return {
            "mode": self.mode,
            **snap,
            "pose": {k: round(v, 4) for k, v in self.pose.items()},
            "velocity": {"linear": round(self.v, 3), "angular": round(self.w, 3)},
            "stationary": self.safety.motors_stopped,
            "path": path,
            "obstacles": self.world.scan_obstacles(self.pose["x"], self.pose["y"]),
            "estop": self.safety.snapshot(),
            "vision": self.vision(),
        }

    def vision(self):
        """Fake detection matching the tag square the mock camera draws (camera.py)."""
        t = time.time()
        cx = 320 + int(120 * math.sin(t * 0.4))
        x0, x1, y0, y1 = cx - 22, cx + 22, 186, 230
        det = {"width": 640, "height": 480, "processing_ms": 18.0, "tags": [
            {"id": 2, "corners": [[x0, y0], [x1, y0], [x1, y1], [x0, y1]], "distance": 1.6}]}
        names = {str(tid): n for n, (_, _, _, tid) in self.world.places.items()}
        camera = {"streaming": True, "source": "mock", "encoder": "mock", "resolution": [640, 480],
                  "detect_fps": 10.0, "calibrated": True, "error": None}
        return vision_summary(det, 0.0, names, camera, 0.0)

    def map_msg(self):
        return self._map_msg

    def places_msg(self):
        tags = {str(v[3]): k for k, v in {**self.world.places, **self.world.unregistered}.items()}
        return {"type": "places", "version": self.places_version, "tags": tags, "places": [
            {"name": p.name, "tag_id": p.tag_id, "x": p.x, "y": p.y, "theta": p.theta}
            for p in self.places.values()]}

    def heartbeat(self):
        self.safety.heartbeat()

    async def command(self, intent, destination, transcript):
        ok, reason = self.tasks.handle_command(intent, destination)
        return {"ok": ok, "reason": reason}

    async def cancel(self):
        ok, reason = self.tasks.handle_cancel()
        return {"ok": ok, "reason": reason}

    async def voice_activity(self, active):
        self.tasks.set_voice_active(active)

    async def estop(self):
        if self.estop_fail:
            await asyncio.sleep(10)   # simulate a Pi that never answers
        return self.safety.request_estop("dashboard")

    async def estop_reset(self):
        return self.safety.request_reset()

    def status_line(self):
        return f"{self.tasks.state}  x={self.pose['x']:.2f} y={self.pose['y']:.2f}"

    def add_unregistered_place(self):
        for name, (x, y, th, tid) in list(self.world.unregistered.items()):
            self.places[name] = Place(name, x, y, th, tid)
            del self.world.unregistered[name]
            self.places_version += 1
            return name
        return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mode", choices=["navigation", "mapping"], default="navigation")
    ap.add_argument("--webcam", help="e.g. /dev/video0 (default: synthetic test video)")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--camera-port", type=int, default=8889)
    args = ap.parse_args()

    sim = Sim(args.mode)
    app = create_app(sim)

    @app.post("/mock/physical_estop")
    async def physical(engaged: bool):
        sim.safety.set_physical(engaged)
        return {"physical_engaged": sim.safety.physical_engaged}

    @app.post("/mock/estop_fail")
    async def estop_fail(on: bool):
        sim.estop_fail = on
        return {"estop_fail": on}

    @app.post("/mock/hw_fault")
    async def hw_fault(on: bool):
        sim.safety.set_controller_ok(not on)
        return {"hardware_fault": on}

    @app.post("/mock/stm32_ack")
    async def stm32_ack(on: bool):
        sim.stm32_ack = on
        return {"stm32_ack": on}

    @app.post("/mock/add_place")
    async def add_place():
        return {"added": sim.add_unregistered_place()}

    cam_app = create_camera_app(sim.status_line, args.webcam)

    async def serve():
        servers = [
            uvicorn.Server(uvicorn.Config(app, host=args.host, port=args.port, log_level="warning")),
            uvicorn.Server(uvicorn.Config(cam_app, host=args.host, port=args.camera_port, log_level="warning")),
        ]
        print(f"mock robot: ws://localhost:{args.port}/ws  camera: http://localhost:{args.camera_port}/cam/whep  "
              f"mode={args.mode}", flush=True)
        await asyncio.gather(sim.run(), *(s.serve() for s in servers))

    asyncio.run(serve())


if __name__ == "__main__":
    main()
