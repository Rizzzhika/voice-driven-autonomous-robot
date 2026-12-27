"""ROS 2 wrapper around TaskCore (core.py).

Topics
  sub  /task_manager/command         std_msgs/String  JSON from robot_gateway
  pub  /task_manager/command_result  std_msgs/String  JSON {request_id, ok, reason}
  pub  /task_manager/state           std_msgs/String  JSON TaskCore.snapshot(), 10 Hz
  sub  /safety/estop_active          std_msgs/Bool    (latched) from safety_supervisor
  sub  /places                       std_msgs/String  (latched) JSON from place_registry
  sub  /odom                         nav_msgs/Odometry  (to know when the robot is stationary)
  TF   map -> base_link                                  (to know when the robot is at Home)
Action client
  navigate_to_pose                   nav2_msgs/action/NavigateToPose

Parameter nav_backend:=fake replaces Nav2 with a stand-in that "arrives" after a
delay, for testing the dashboard ⇄ ROS wiring on a laptop without Nav2.
"""

from __future__ import annotations

import json
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener

from task_manager.core import Config, Place, TaskCore

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


class Nav2Adapter:
    """send_goal/cancel_goal for TaskCore, backed by the Nav2 NavigateToPose action."""

    def __init__(self, node: "TaskManagerNode"):
        from nav2_msgs.action import NavigateToPose
        from rclpy.action import ActionClient

        self.node = node
        self.Action = NavigateToPose
        self.client = ActionClient(node, NavigateToPose, "navigate_to_pose")
        self.token = 0
        self.handles = {}          # token -> goal handle
        self.cancel_requested = set()

    def send_goal(self, x, y, theta):
        from action_msgs.msg import GoalStatus

        self.token += 1
        token = self.token
        if not self.client.server_is_ready():
            self.node.get_logger().error("Nav2 navigate_to_pose server not available")
            self.node.defer(lambda: self.node.core.on_nav_result(token, "failed"))
            return token
        goal = self.Action.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(theta / 2)
        goal.pose.pose.orientation.w = math.cos(theta / 2)

        def on_accept(fut):
            handle = fut.result()
            if not handle.accepted:
                self.node.core.on_nav_result(token, "failed")
                return
            self.handles[token] = handle
            handle.get_result_async().add_done_callback(on_result)
            if token in self.cancel_requested:  # cancel arrived before Nav2 accepted the goal
                self.cancel_requested.discard(token)
                handle.cancel_goal_async()

        def on_result(fut):
            self.handles.pop(token, None)
            status = fut.result().status
            result = {GoalStatus.STATUS_SUCCEEDED: "succeeded",
                      GoalStatus.STATUS_CANCELED: "canceled"}.get(status, "failed")
            self.node.core.on_nav_result(token, result)

        self.client.send_goal_async(goal).add_done_callback(on_accept)
        return token

    def cancel_goal(self, token):
        handle = self.handles.get(token)
        if handle is not None:
            handle.cancel_goal_async()
        else:
            self.cancel_requested.add(token)  # not accepted yet; cancelled in on_accept


class NoNav:
    """Used when Nav2's messages are missing: goals fail at once with a clear reason."""

    def __init__(self, node):
        self.node = node
        self.token = 0

    def send_goal(self, x, y, theta):
        self.token += 1
        token = self.token
        self.node.defer(lambda: self.node.core.on_nav_result(token, "failed"))
        return token

    def cancel_goal(self, token):
        pass


class FakeNav:
    """Laptop testing only: 'arrives' after distance / 0.3 m/s, no motion."""

    def __init__(self, node):
        self.node = node
        self.token = 0
        self.timers = {}

    def send_goal(self, x, y, theta):
        self.token += 1
        token = self.token
        delay = max(1.0, math.hypot(x, y) / 0.3)

        def done():
            self.timers.pop(token).cancel()
            self.node.core.on_nav_result(token, "succeeded")

        self.timers[token] = self.node.create_timer(delay, done)
        return token

    def cancel_goal(self, token):
        t = self.timers.pop(token, None)
        if t:
            t.cancel()
            self.node.defer(lambda: self.node.core.on_nav_result(token, "canceled"))


class TaskManagerNode(Node):
    def __init__(self):
        super().__init__("task_manager")
        p = self.declare_parameter
        cfg = Config(
            wait_s=p("wait_s", 10.0).value,
            inspect_s=p("inspect_s", 15.0).value,
            home_name=p("home_name", "Home").value,
            home_tolerance_m=p("home_tolerance_m", 0.35).value,
            patrol_route=list(p("patrol_route", [""]).value) or None,
            patrol_area=p("patrol_area", "Lab").value,
        )
        if cfg.patrol_route == [""]:
            cfg.patrol_route = None
        self.map_frame = p("map_frame", "map").value
        self.base_frame = p("base_frame", "base_link").value
        self.stationary_speed = p("stationary_speed", 0.02).value
        backend = p("nav_backend", "nav2").value

        self.places: dict[str, Place] = {}
        self.speed = 0.0
        self.still_since = time.monotonic()
        self._deferred = []

        if backend == "fake":
            nav = FakeNav(self)
        else:
            try:
                nav = Nav2Adapter(self)
            except ImportError:
                self.get_logger().error("nav2_msgs is not installed (sudo apt install ros-humble-nav2-msgs): "
                                        "every navigation goal will fail until it is")
                nav = NoNav(self)
        self.core = TaskCore(nav, lambda: self.places, cfg)

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.state_pub = self.create_publisher(String, "/task_manager/state", 10)
        self.result_pub = self.create_publisher(String, "/task_manager/command_result", 10)
        self.create_subscription(String, "/task_manager/command", self.on_command, 10)
        self.create_subscription(Bool, "/safety/estop_active", lambda m: self.core.on_estop(m.data), LATCHED)
        self.create_subscription(String, "/places", self.on_places, LATCHED)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_timer(0.1, self.tick)
        self.get_logger().info(f"task_manager ready (nav_backend={backend})")

    def defer(self, fn):
        self._deferred.append(fn)

    def on_places(self, msg):
        try:
            data = json.loads(msg.data)
            self.places = {d["name"]: Place(d["name"], d["x"], d["y"], d.get("theta", 0.0), d.get("tag_id"))
                           for d in data.get("places", [])}
            self.tag_names = {str(v) for v in (data.get("tags") or {}).values()}
        except (ValueError, KeyError) as exc:
            self.get_logger().error(f"bad /places message: {exc}")

    def on_odom(self, msg: Odometry):
        t = msg.twist.twist
        self.speed = abs(t.linear.x) + 0.2 * abs(t.angular.z)

    def on_command(self, msg):
        try:
            cmd = json.loads(msg.data)
        except ValueError:
            return
        kind = cmd.get("type")
        dest = cmd.get("destination")
        if kind == "command" and dest and dest not in self.places and dest in getattr(self, "tag_names", set()):
            ok, reason = False, (f"{dest} has a tag but isn't mapped yet: drive past its tag in mapping mode "
                                 f"(or: ros2 topic pub --once /places/mark_here std_msgs/msg/String \"{{data: {dest}}}\")")
        elif kind == "command":
            ok, reason = self.core.handle_command(cmd.get("intent"), cmd.get("destination"))
            self.get_logger().info(f"command {cmd.get('intent')} {cmd.get('destination')!r}: ok={ok} {reason or ''}")
        elif kind == "cancel":
            ok, reason = self.core.handle_cancel()
        elif kind == "voice_activity":
            self.core.set_voice_active(bool(cmd.get("active")))
            return
        else:
            ok, reason = False, f"unknown command type {kind!r}"
        self.result_pub.publish(String(data=json.dumps({"request_id": cmd.get("request_id"), "ok": ok, "reason": reason})))
        self.publish_state()

    def pose(self):
        try:
            tf = self.tf.lookup_transform(self.map_frame, self.base_frame, rclpy.time.Time())
        except Exception:
            return None
        q = tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return {"x": tf.transform.translation.x, "y": tf.transform.translation.y, "theta": yaw}

    def tick(self):
        now = time.monotonic()
        while self._deferred:
            self._deferred.pop(0)()
        if self.speed > self.stationary_speed:
            self.still_since = None
        elif self.still_since is None:
            self.still_since = now
        stationary = self.still_since is not None and now - self.still_since > 0.3
        self.core.tick(now, stationary, self.pose())
        self.publish_state()

    def publish_state(self):
        self.state_pub.publish(String(data=json.dumps(self.core.snapshot())))


def main():
    rclpy.init()
    node = TaskManagerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
        except KeyboardInterrupt:  # second Ctrl+C during shutdown
            pass
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
