"""robot_gateway: bridges ROS 2 to the dashboard (WebSocket/HTTP, see docs/protocol.md).

ROS runs in a background thread; FastAPI/uvicorn runs in the main thread. All ROS
callbacks only update `self.*` under a lock; the server reads snapshots.

Inputs
  /task_manager/state   std_msgs/String   JSON (task state machine)
  /safety/state         std_msgs/String   JSON (e-stop status)
  /places               std_msgs/String   JSON (latched)
  /map                  nav_msgs/OccupancyGrid (latched)
  /plan                 nav_msgs/Path     (Nav2 global plan)
  /scan                 sensor_msgs/LaserScan  (live obstacles)
  /odom                 nav_msgs/Odometry
  TF map -> base_link, map -> laser frame
Outputs
  /task_manager/command  std_msgs/String JSON  (results on /task_manager/command_result)
  /safety/heartbeat      std_msgs/Empty
  /safety/estop, /safety/reset   std_srvs/Trigger clients
"""

from __future__ import annotations

import asyncio
import base64
import itertools
import json
import math
import os
import threading
import time
import zlib

import numpy as np
import rclpy
import uvicorn
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan, Range
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from robot_gateway import teleop as T
from robot_gateway.server import create_app
from robot_gateway.vision import vision_summary

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
MOVING_STATES = {"EXECUTING", "CANCELLING"}
STALE_S = 1.0


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class GatewayNode(Node):
    def __init__(self):
        super().__init__("robot_gateway")
        self.mode = self.declare_parameter("mode", "navigation").value
        self.port = self.declare_parameter("port", 8765).value
        self.map_frame = self.declare_parameter("map_frame", "map").value
        self.base_frame = self.declare_parameter("base_frame", "base_link").value
        self.max_obstacles = self.declare_parameter("max_obstacles", 120).value

        self.lock = threading.Lock()
        self.loop: asyncio.AbstractEventLoop | None = None
        self.task_state: dict | None = None
        self.task_at = 0.0
        self.safety_state: dict | None = None
        self.safety_at = 0.0
        self.places = {"type": "places", "version": 0, "places": []}
        self.latest_map = None
        self.map_grid = None  # (np.int8 HxW, resolution, ox, oy)
        self.map_version = 0
        self.pose = None
        self.velocity = {"linear": 0.0, "angular": 0.0}
        self.path: list = []
        self.path_at = 0.0
        self.obstacles: list = []
        self.obstacles_at = 0.0
        self.tag_names: dict = {}
        self.detections = None
        self.detections_at = 0.0
        self.camera_status = None
        self.camera_status_at = 0.0
        self._last_scan = 0.0
        self.pending: dict[str, asyncio.Future] = {}
        self.ids = itertools.count(1)

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)

        self.cmd_pub = self.create_publisher(String, "/task_manager/command", 10)
        self.hb_pub = self.create_publisher(Empty, "/safety/heartbeat", 10)
        # every voice instruction from the dashboard, with the robot's decision
        self.voice_pub = self.create_publisher(String, "/voice/command", 10)
        self.estop_cli = self.create_client(Trigger, "/safety/estop")
        self.reset_cli = self.create_client(Trigger, "/safety/reset")

        self.create_subscription(String, "/task_manager/state", self.on_task_state, 10)
        self.create_subscription(String, "/task_manager/command_result", self.on_result, 10)
        self.create_subscription(String, "/safety/state", self.on_safety_state, 10)
        self.create_subscription(String, "/places", self.on_places, LATCHED)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, LATCHED)
        self.create_subscription(Path, "/plan", self.on_plan, 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_subscription(String, "/apriltag/detections", self.on_detections, 10)
        self.create_subscription(String, "/camera/status", self.on_camera_status, 10)
        self.create_timer(0.1, self.update_pose)    # 10 Hz: the dashboard redraws at 10 Hz

        # Keyboard driving (mapping mode only): arrow keys -> /cmd_vel_unsafe -> safety_supervisor.
        p = self.declare_parameter
        self.teleop_cfg = T.TeleopConfig(
            max_linear=float(p("teleop_max_linear", 0.20).value),
            max_angular=float(p("teleop_max_angular", 2.0).value),
            stop_m=float(p("teleop_lidar_stop_m", 0.25).value),
            us_stop_m=float(p("teleop_ultrasonic_stop_m", 0.20).value))
        self.teleop_timeout = float(p("teleop_timeout_s", 0.5).value)   # key held = 10 msgs/s; 0.5 s tolerates Wi-Fi jitter
        self.save_map_script = os.path.expanduser(
            p("save_map_script", "~/dashboard_robotics/scripts/save_map.sh").value)
        self.teleop_pub = self.create_publisher(Twist, "/cmd_vel_unsafe", 10)
        self.teleop_last = 0.0
        self.teleop_moving = False
        self.teleop_blocked = None
        self.scan_raw: LaserScan | None = None
        self.scan_raw_t = 0.0
        self.places_save_cli = self.create_client(Trigger, "/places/save")
        self.us_range: float | None = None
        self.us_at = 0.0
        self.create_subscription(Range, "/ultrasonic/range", self.on_range, qos_profile_sensor_data)
        self.create_timer(0.1, self.teleop_watchdog)

    # ------------------------------------------------------------------ ROS callbacks
    def on_task_state(self, msg):
        with self.lock:
            self.task_state = json.loads(msg.data)
            self.task_at = time.monotonic()

    def on_safety_state(self, msg):
        with self.lock:
            self.safety_state = json.loads(msg.data)
            self.safety_at = time.monotonic()

    def on_places(self, msg):
        data = json.loads(msg.data)
        with self.lock:
            # "tags": every name the robot knows a tag for, mapped or not, so voice can hear all of them
            self.places = {"type": "places", "version": data.get("version", 0), "places": data.get("places", []),
                           "tags": data.get("tags", {})}
            self.tag_names = data.get("tags", {})

    def on_detections(self, msg):
        data = json.loads(msg.data)
        with self.lock:
            self.detections = data
            self.detections_at = time.monotonic()

    def on_camera_status(self, msg):
        data = json.loads(msg.data)
        with self.lock:
            self.camera_status = data
            self.camera_status_at = time.monotonic()

    def on_map(self, msg: OccupancyGrid):
        info = msg.info
        grid = np.frombuffer(bytes(memoryview(msg.data)), dtype=np.int8)
        encoded = base64.b64encode(zlib.compress(grid.tobytes(), 6)).decode()
        with self.lock:
            self.map_version += 1
            self.map_grid = (grid.reshape(info.height, info.width), info.resolution,
                             info.origin.position.x, info.origin.position.y)
            self.latest_map = {
                "type": "map", "version": self.map_version,
                "width": info.width, "height": info.height, "resolution": info.resolution,
                "origin": {"x": info.origin.position.x, "y": info.origin.position.y},
                "encoding": "int8-zlib-base64", "data": encoded,
            }

    def on_plan(self, msg: Path):
        pts = [[round(p.pose.position.x, 3), round(p.pose.position.y, 3)] for p in msg.poses]
        step = max(1, len(pts) // 300)
        with self.lock:
            self.path = pts[::step] + (pts[-1:] if pts and (len(pts) - 1) % step else [])
            self.path_at = time.monotonic()

    def on_odom(self, msg: Odometry):
        t = msg.twist.twist
        self.velocity = {"linear": round(t.linear.x, 3), "angular": round(t.angular.z, 3)}

    def update_pose(self):
        try:
            tf = self.tf.lookup_transform(self.map_frame, self.base_frame, rclpy.time.Time())
        except Exception:
            return
        tr = tf.transform
        with self.lock:
            self.pose = {"x": round(tr.translation.x, 4), "y": round(tr.translation.y, 4),
                         "theta": round(yaw_of(tr.rotation), 4)}

    def on_range(self, msg: Range):
        with self.lock:
            self.us_range, self.us_at = msg.range, time.monotonic()

    def on_scan(self, msg: LaserScan):
        self.scan_raw, self.scan_raw_t = msg, time.monotonic()   # full rate, for the keyboard guard
        now = time.monotonic()
        if now - self._last_scan < 0.2:  # 5 Hz is plenty for the dashboard
            return
        self._last_scan = now
        try:
            tf = self.tf.lookup_transform(self.map_frame, msg.header.frame_id, rclpy.time.Time())
        except Exception:
            return
        r = np.asarray(msg.ranges, dtype=np.float32)
        a = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        ok = np.isfinite(r) & (r > msg.range_min) & (r < min(msg.range_max, 6.0))
        r, a = r[ok], a[ok]
        tr = tf.transform
        yaw = yaw_of(tr.rotation)
        xs = tr.translation.x + r * np.cos(a + yaw)
        ys = tr.translation.y + r * np.sin(a + yaw)
        with self.lock:
            mg = self.map_grid
        if mg is not None:
            # keep only hits in cells the saved map says are free = new obstacles
            grid, res, ox, oy = mg
            cx = ((xs - ox) / res).astype(int)
            cy = ((ys - oy) / res).astype(int)
            inside = (cx >= 1) & (cy >= 1) & (cx < grid.shape[1] - 1) & (cy < grid.shape[0] - 1)
            keep = np.zeros_like(inside)
            idx = np.nonzero(inside)[0]
            if idx.size:
                # free in a 3x3 neighbourhood, so points right next to walls are ignored
                neigh = np.stack([grid[cy[idx] + dy, cx[idx] + dx] for dy in (-1, 0, 1) for dx in (-1, 0, 1)])
                keep[idx] = ((neigh >= 0) & (neigh < 50)).all(axis=0)
            xs, ys = xs[keep], ys[keep]
        step = max(1, len(xs) // self.max_obstacles)
        pts = [[round(float(x), 3), round(float(y), 3)] for x, y in zip(xs[::step], ys[::step])]
        with self.lock:
            self.obstacles = pts
            self.obstacles_at = now

    def on_result(self, msg):
        data = json.loads(msg.data)
        fut = self.pending.pop(data.get("request_id"), None)
        if fut and self.loop:
            self.loop.call_soon_threadsafe(lambda: fut.done() or fut.set_result(data))

    # ------------------------------------------------------------------ backend API (server.py)
    def state(self):
        now = time.monotonic()
        with self.lock:
            task = dict(self.task_state) if self.task_state else None
            task_ok = task is not None and now - self.task_at < STALE_S
            safety = dict(self.safety_state) if self.safety_state else None
            safety_ok = safety is not None and now - self.safety_at < STALE_S
            robot_state = task["robot_state"] if task else "IDLE"
            path = self.path if robot_state in MOVING_STATES and now - self.path_at < 5 else []
            obstacles = self.obstacles if now - self.obstacles_at < 2 else []
            pose = self.pose
            velocity = dict(self.velocity)
            vision = vision_summary(self.detections, now - self.detections_at, self.tag_names,
                                    self.camera_status, now - self.camera_status_at)
        out = {
            "mode": self.mode,
            "teleop": {"enabled": self.mode == "mapping", "blocked": self.teleop_blocked,
                       "moving": self.teleop_moving},
            "vision": vision,
            "robot_state": robot_state,
            "activity": task["activity"] if task else "Waiting for task manager…",
            "task": task.get("task") if task else None,
            "countdown": task.get("countdown") if task else None,
            "ptt_allowed": bool(task and task_ok and safety_ok and task.get("ptt_allowed")),
            "cancel_allowed": bool(task and task_ok and task.get("cancel_allowed")),
            "message": task.get("message") if task else None,
            "pose": pose,
            "velocity": velocity,
            "stationary": bool(safety and safety.get("motors_stopped")),
            "path": path,
            "obstacles": obstacles,
            "estop": safety or {"active": False, "source": None, "physical_engaged": False, "motors_stopped": False,
                                "reset_allowed": False, "reset_blocked_reason": None},
        }
        if not task_ok:
            out["message"] = "Task manager is not responding"
        if not safety_ok:
            out["message"] = "Safety supervisor is not responding"
        return out

    def map_msg(self):
        with self.lock:
            return self.latest_map

    def places_msg(self):
        with self.lock:
            return self.places

    def heartbeat(self):
        self.hb_pub.publish(Empty())

    # ------------------------------------------------------------------ keyboard driving
    def _teleop_points(self):
        msg = self.scan_raw
        if msg is None or time.monotonic() - self.scan_raw_t > 0.5:
            return []                           # no fresh LiDAR scan: only the ultrasonic guards
        try:
            tf = self.tf.lookup_transform(self.base_frame, msg.header.frame_id, rclpy.time.Time())
            tr = tf.transform
            lx, ly, lyaw = tr.translation.x, tr.translation.y, yaw_of(tr.rotation)
        except Exception:
            lx = ly = lyaw = 0.0
        return T.scan_to_base(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max,
                              lx, ly, lyaw, max_range=1.0)

    def teleop(self, forward: float, turn: float, level: float, brake: bool) -> dict:
        """One keyboard message (~10 Hz while a key is held). Only in mapping mode."""
        if self.mode != "mapping":
            return {"ok": False, "reason": "Keyboard driving is only for mapping; the robot drives itself now"}
        if not getattr(self, "_teleop_logged", False):
            self._teleop_logged = True
            self.get_logger().info("keyboard driving: first command received")
        if brake:
            forward = turn = 0.0
        lin, ang = T.command(forward, turn, level, self.teleop_cfg)
        with self.lock:
            us = self.us_range if time.monotonic() - self.us_at < 0.5 else None
        front, rear, reason = T.blocked(self._teleop_points(), us, self.teleop_cfg)
        lin2, ang2 = T.guard(lin, ang, front, rear)
        self.teleop_blocked = reason if lin2 != lin else None
        out = Twist()
        out.linear.x, out.angular.z = lin2, ang2
        self.teleop_pub.publish(out)
        self.teleop_last = time.monotonic()
        self.teleop_moving = bool(lin2 or ang2)
        return {"ok": True, "blocked": self.teleop_blocked}

    def teleop_watchdog(self):
        # Key released, tab hidden or connection lost: no messages -> stop (once).
        if self.teleop_moving and time.monotonic() - self.teleop_last > self.teleop_timeout:
            self.teleop_pub.publish(Twist())
            self.teleop_moving = False
            self.teleop_blocked = None

    async def save_map(self) -> dict:
        """Mapping finished: save the map (for AMCL) and the places database."""
        if self.mode != "mapping":
            return {"ok": False, "reason": "Not in mapping mode"}
        if not os.path.exists(self.save_map_script):
            return {"ok": False, "reason": f"{self.save_map_script} not found"}
        proc = await asyncio.create_subprocess_exec(
            "bash", self.save_map_script, "map",
            stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT)
        try:
            out, _ = await asyncio.wait_for(proc.communicate(), 60)
        except asyncio.TimeoutError:
            proc.kill()
            return {"ok": False, "reason": "saving the map took too long"}
        text = out.decode(errors="replace").strip().splitlines()
        if proc.returncode != 0:
            return {"ok": False, "reason": (text[-1] if text else "save_map.sh failed")}
        try:
            await self._call(self.places_save_cli, 5.0)
        except (RuntimeError, asyncio.TimeoutError):
            pass                                  # places are also saved automatically
        return {"ok": True, "reason": None, "detail": text[-1] if text else "map saved"}

    async def _task_request(self, payload: dict, timeout=1.5) -> dict:
        rid = f"gw-{next(self.ids)}"
        self.loop = asyncio.get_running_loop()  # ROS callbacks hand results back to this loop
        fut = self.loop.create_future()
        self.pending[rid] = fut
        self.cmd_pub.publish(String(data=json.dumps({**payload, "request_id": rid})))
        try:
            res = await asyncio.wait_for(fut, timeout)
            return {"ok": bool(res.get("ok")), "reason": res.get("reason")}
        except asyncio.TimeoutError:
            self.pending.pop(rid, None)
            return {"ok": False, "reason": "Task manager did not respond"}

    async def command(self, intent, destination, transcript):
        self.get_logger().info(f"voice command: {intent} {destination!r} (heard: {transcript!r})")
        res = await self._task_request({"type": "command", "intent": intent, "destination": destination})
        self.voice_pub.publish(String(data=json.dumps({
            "intent": intent, "destination": destination, "transcript": transcript,
            "accepted": res["ok"], "reason": res.get("reason"), "stamp": time.time(),
        })))
        return res

    async def cancel(self):
        return await self._task_request({"type": "cancel"})

    async def voice_activity(self, active):
        self.cmd_pub.publish(String(data=json.dumps({"type": "voice_activity", "active": bool(active)})))

    async def _call(self, client, timeout):
        if not client.service_is_ready():
            raise RuntimeError(f"{client.srv_name} service is not available")
        loop = asyncio.get_running_loop()
        fut = loop.create_future()
        ros_fut = client.call_async(Trigger.Request())
        ros_fut.add_done_callback(lambda f: loop.call_soon_threadsafe(lambda: fut.done() or fut.set_result(f.result())))
        return await asyncio.wait_for(fut, timeout)

    async def estop(self):
        try:
            res = await self._call(self.estop_cli, 0.35)
        except (RuntimeError, asyncio.TimeoutError) as exc:
            return {"ok": False, "latched": False, "motors_stopped": False, "reason": str(exc) or "timeout"}
        ack = json.loads(res.message or "{}")
        return {"ok": bool(res.success and ack.get("latched")), "latched": bool(ack.get("latched")),
                "motors_stopped": bool(ack.get("motors_stopped"))}

    async def estop_reset(self):
        try:
            res = await self._call(self.reset_cli, 5.0)   # the STM32 handshake may take up to 3 s
        except (RuntimeError, asyncio.TimeoutError) as exc:
            return {"ok": False, "reason": str(exc) or "timeout"}
        return {"ok": bool(res.success), "reason": res.message or None}


def main():
    # uvicorn owns Ctrl+C; ROS is shut down by us afterwards, in order.
    from rclpy.signals import SignalHandlerOptions

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = GatewayNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    def spin():
        try:
            executor.spin()
        except Exception:  # context shut down while spinning
            pass

    spin_thread = threading.Thread(target=spin, daemon=True)
    spin_thread.start()

    app = create_app(node)

    node.get_logger().info(f"robot_gateway on ws://0.0.0.0:{node.port}/ws (mode={node.mode})")
    try:
        uvicorn.run(app, host="0.0.0.0", port=node.port, log_level="warning", lifespan="off")
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown(timeout_sec=1.0)
        spin_thread.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
