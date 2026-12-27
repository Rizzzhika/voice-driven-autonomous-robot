"""nav_lite: a stand-in for Nav2 until the LiDAR is fitted.

Serves the same `navigate_to_pose` action (nav2_msgs/NavigateToPose) that the
task_manager already uses, so nothing else changes when you switch to real Nav2
(launch robot.launch.py nav:=nav2).

It drives straight lines on the ESTIMATED odometry (no encoders, no LiDAR), so it is
only accurate over short distances in open space. It also publishes:
  /plan  nav_msgs/Path          straight line to the goal (drawn on the dashboard)
  /map   nav_msgs/OccupancyGrid blank "unknown" grid so the dashboard shows the robot
  TF     map -> odom            identity (no localisation yet)
Velocity output goes to /cmd_vel_unsafe (gated by the safety supervisor).
"""

from __future__ import annotations

import math
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Range
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformListener

from nav_lite.controller import GoTo, Params

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class NavLite(Node):
    def __init__(self):
        super().__init__("nav_lite")
        d = Params()
        p = self.declare_parameter
        self.params = Params(**{k: type(v)(p(k, v).value) for k, v in vars(d).items()})
        self.map_frame = p("map_frame", "map").value
        self.odom_frame = p("odom_frame", "odom").value
        self.base_frame = p("base_frame", "base_link").value
        self.rate = p("rate_hz", 20.0).value
        self.goal_timeout_base = p("goal_timeout_base_s", 20.0).value
        self.goal_timeout_per_m = p("goal_timeout_per_m_s", 15.0).value
        map_size = p("map_size_m", 12.0).value
        map_res = p("map_resolution", 0.05).value

        self.cmd_pub = self.create_publisher(Twist, p("cmd_vel_topic", "/cmd_vel_unsafe").value, 10)
        self.plan_pub = self.create_publisher(Path, "/plan", 10)
        self.map_pub = self.create_publisher(OccupancyGrid, "/map", LATCHED)
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.range_m = None
        self.range_t = 0.0
        self.create_subscription(Range, "/ultrasonic/range", self.on_range, qos_profile_sensor_data)

        if p("publish_map_to_odom", True).value:
            self.static_tf = StaticTransformBroadcaster(self)
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id, t.child_frame_id = self.map_frame, self.odom_frame
            t.transform.rotation.w = 1.0
            self.static_tf.sendTransform(t)
        if p("publish_blank_map", True).value:
            self.publish_blank_map(map_size, map_res)

        self.lock = threading.Lock()
        self.active_goal = None
        self.server = ActionServer(self, NavigateToPose, "navigate_to_pose", execute_callback=self.execute,
                                   goal_callback=lambda _g: GoalResponse.ACCEPT,
                                   handle_accepted_callback=self.on_accepted,
                                   cancel_callback=lambda _g: CancelResponse.ACCEPT,
                                   callback_group=ReentrantCallbackGroup())
        self.get_logger().info("nav_lite ready: navigate_to_pose (no LiDAR — short, open-space moves only)")

    def publish_blank_map(self, size, res):
        n = int(size / res)
        m = OccupancyGrid()
        m.header.frame_id = self.map_frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.info.resolution = res
        m.info.width = m.info.height = n
        m.info.origin.position.x = m.info.origin.position.y = -size / 2
        m.info.origin.orientation.w = 1.0
        m.data = [-1] * (n * n)
        self.map_pub.publish(m)

    def on_range(self, msg: Range):
        self.range_m, self.range_t = msg.range, time.monotonic()

    def current_range(self):
        if self.range_m is None or time.monotonic() - self.range_t > 0.5:
            return None
        return self.range_m

    def pose(self):
        try:
            t = self.tf.lookup_transform(self.map_frame, self.base_frame, rclpy.time.Time())
        except Exception:
            return None
        tr = t.transform
        return tr.translation.x, tr.translation.y, yaw_of(tr.rotation)

    def on_accepted(self, goal_handle):
        with self.lock:
            old = self.active_goal
            self.active_goal = goal_handle
        if old is not None and old.is_active:
            self.get_logger().info("new goal replaces the running one")
        goal_handle.execute()

    def plan(self, x, y, gx, gy):
        path = Path()
        path.header.frame_id = self.map_frame
        path.header.stamp = self.get_clock().now().to_msg()
        steps = max(2, int(math.hypot(gx - x, gy - y) / 0.1))
        for i in range(steps + 1):
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = x + (gx - x) * i / steps
            ps.pose.position.y = y + (gy - y) * i / steps
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.plan_pub.publish(path)

    def stop(self):
        self.cmd_pub.publish(Twist())

    def execute(self, goal_handle):
        g = goal_handle.request.pose
        gx, gy, gyaw = g.pose.position.x, g.pose.position.y, yaw_of(g.pose.orientation)
        if g.header.frame_id and g.header.frame_id != self.map_frame:
            self.get_logger().warn(f"goal frame '{g.header.frame_id}' treated as '{self.map_frame}'")
        ctl = GoTo(gx, gy, gyaw, self.params)
        result = NavigateToPose.Result()
        start = time.monotonic()
        pose = None
        for _ in range(40):                      # wait up to 2 s for TF
            pose = self.pose()
            if pose:
                break
            time.sleep(0.05)
        if pose is None:
            self.get_logger().error(f"no TF {self.map_frame} -> {self.base_frame}: is stm32_bridge running?")
            goal_handle.abort()
            return result
        timeout = self.goal_timeout_base + self.goal_timeout_per_m * ctl.distance(pose[0], pose[1])
        self.get_logger().info(f"goal ({gx:.2f}, {gy:.2f}) — {ctl.distance(pose[0], pose[1]):.2f} m away")
        self.plan(pose[0], pose[1], gx, gy)
        last_plan = time.monotonic()
        period = 1.0 / self.rate

        while rclpy.ok():
            if self.active_goal is not goal_handle:      # replaced by a newer goal
                goal_handle.abort()
                return result
            if goal_handle.is_cancel_requested:
                self.stop()
                goal_handle.canceled()
                self.get_logger().info("goal cancelled")
                return result
            now = time.monotonic()
            pose = self.pose() or pose
            lin, ang = ctl.step(*pose, self.current_range(), now)
            if ctl.phase == GoTo.DONE:
                self.stop()
                goal_handle.succeed()
                self.get_logger().info("goal reached")
                return result
            if ctl.phase == GoTo.FAILED or now - start > timeout:
                self.stop()
                self.get_logger().warn(f"goal failed: {ctl.reason or 'timeout'}")
                goal_handle.abort()
                return result
            cmd = Twist()
            cmd.linear.x, cmd.angular.z = lin, ang
            self.cmd_pub.publish(cmd)

            fb = NavigateToPose.Feedback()
            fb.current_pose.header.frame_id = self.map_frame
            fb.current_pose.pose.position.x, fb.current_pose.pose.position.y = pose[0], pose[1]
            fb.distance_remaining = ctl.distance(pose[0], pose[1])
            goal_handle.publish_feedback(fb)
            if now - last_plan > 1.0:
                self.plan(pose[0], pose[1], gx, gy)
                last_plan = now
            time.sleep(period)
        return result


def main():
    rclpy.init()
    node = NavLite()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.stop()
            node.destroy_node()
        except Exception:
            pass
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
