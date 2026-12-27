"""ROS 2 wrapper around SafetyCore (core.py).

The velocity gate sits between Nav2 (and teleop) and the motor driver:
    Nav2 / teleop  --/cmd_vel_unsafe-->  safety_supervisor  --/cmd_vel-->  STM32 bridge
Remap Nav2's FINAL output (velocity_smoother's cmd_vel_smoothed, or controller_server's
cmd_vel if you don't use the smoother) to /cmd_vel_unsafe — see SETUP.md. Nothing else
may publish /cmd_vel. While EMERGENCY_STOP is latched only zero velocity reaches
/cmd_vel, and /safety/motor_enable is False.

Services
  /safety/estop   std_srvs/Trigger   latch EMERGENCY_STOP (message = JSON ack)
  /safety/reset   std_srvs/Trigger   reset if permitted (message = reason if refused)
Topics
  sub  /cmd_vel_unsafe           geometry_msgs/Twist   from Nav2 / teleop (param input_topic)
  pub  /cmd_vel                  geometry_msgs/Twist   to the motor driver, gated (param output_topic)
  pub  /safety/motor_enable      std_msgs/Bool (latched)  to the STM32: false = latch motors stopped
  sub  /safety/stm32_latched     std_msgs/Bool            STM32 reports its latch state (reset handshake)
  pub  /safety/estop_active      std_msgs/Bool (latched)  to task_manager
  pub  /safety/state             std_msgs/String JSON     to robot_gateway, 10 Hz
  sub  /safety/heartbeat         std_msgs/Empty           from robot_gateway (dashboard alive)
  sub  /safety/physical_estop    std_msgs/Bool            hardware e-stop status line (read only)
  sub  /safety/controller_ok     std_msgs/Bool            STM32 health (optional)
  sub  /odom                     nav_msgs/Odometry        to confirm the wheels have stopped
"""

from __future__ import annotations

import json
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import Trigger

from safety_supervisor.core import SafetyCore

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


class SafetySupervisorNode(Node):
    def __init__(self):
        super().__init__("safety_supervisor")
        hb_timeout = self.declare_parameter("heartbeat_timeout_s", 1.0).value
        self.moving_threshold = self.declare_parameter("moving_threshold", 0.02).value
        self.odom_timeout = self.declare_parameter("odom_timeout_s", 0.5).value
        input_topic = self.declare_parameter("input_topic", "/cmd_vel_unsafe").value
        output_topic = self.declare_parameter("output_topic", "/cmd_vel").value
        # true: a reset only succeeds once the STM32 reports /safety/stm32_latched = false
        self.require_stm32_ack = self.declare_parameter("require_stm32_ack", False).value
        self.stm32_ack_timeout = self.declare_parameter("stm32_ack_timeout_s", 1.0).value
        self.lock = threading.RLock()
        self.stm32_released = threading.Event()
        cb = ReentrantCallbackGroup()
        self.speed = 0.0
        self.last_odom = None

        self.cmd_pub = self.create_publisher(Twist, output_topic, 10)
        self.enable_pub = self.create_publisher(Bool, "/safety/motor_enable", LATCHED)
        self.active_pub = self.create_publisher(Bool, "/safety/estop_active", LATCHED)
        self.state_pub = self.create_publisher(String, "/safety/state", 10)

        self.core = SafetyCore(self._stop_motors, self._notify, heartbeat_timeout_s=hb_timeout,
                               release_motors=self._release_motors)
        self.enable_pub.publish(Bool(data=True))
        self.active_pub.publish(Bool(data=False))

        self.create_subscription(Twist, input_topic, self.on_cmd, 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_subscription(Empty, "/safety/heartbeat", lambda _: self.core.heartbeat(), 10)
        self.create_subscription(Bool, "/safety/physical_estop", self.on_physical, 10)
        self.create_subscription(Bool, "/safety/controller_ok", self.on_controller_ok, 10)
        self.create_subscription(Bool, "/safety/stm32_latched", self.on_stm32_latched, 10, callback_group=cb)
        self.create_service(Trigger, "/safety/estop", self.on_estop, callback_group=cb)
        self.create_service(Trigger, "/safety/reset", self.on_reset, callback_group=cb)
        self.create_timer(0.05, self.tick)
        self.get_logger().info("safety_supervisor ready")

    # SafetyCore hooks ---------------------------------------------------------
    def _stop_motors(self, disabled: bool):
        if disabled:
            self.cmd_pub.publish(Twist())  # immediate zero command
        self.enable_pub.publish(Bool(data=not disabled))
        self.get_logger().warn("MOTORS DISABLED (emergency stop)" if disabled else "motors enabled (reset)")

    def _release_motors(self) -> bool:
        """Ask the STM32 to clear its latch; wait for its confirmation if required."""
        self.stm32_released.clear()
        self.enable_pub.publish(Bool(data=True))
        if not self.require_stm32_ack:
            return True
        ok = self.stm32_released.wait(self.stm32_ack_timeout)
        if not ok:
            self.get_logger().error("STM32 did not confirm the reset within the timeout")
        return ok

    def on_stm32_latched(self, msg: Bool):
        if not msg.data:
            self.stm32_released.set()

    def _notify(self, active: bool):
        self.active_pub.publish(Bool(data=active))

    # inputs --------------------------------------------------------------------
    def on_cmd(self, msg: Twist):
        with self.lock:
            lin, ang = self.core.gate(msg.linear.x, msg.angular.z)
        out = Twist()
        out.linear.x, out.angular.z = lin, ang
        self.cmd_pub.publish(out)

    def on_physical(self, msg: Bool):
        with self.lock:
            self.core.set_physical(msg.data)

    def on_controller_ok(self, msg: Bool):
        with self.lock:
            self.core.set_controller_ok(msg.data)

    def on_odom(self, msg: Odometry):
        t = msg.twist.twist
        self.speed = abs(t.linear.x) + 0.2 * abs(t.angular.z)
        self.last_odom = time.monotonic()

    def on_estop(self, _req, res):
        with self.lock:
            ack = self.core.request_estop("dashboard")
        self.get_logger().warn("EMERGENCY STOP requested from dashboard")
        res.success = True
        res.message = json.dumps(ack)
        return res

    def on_reset(self, _req, res):
        # Not under self.lock: the STM32 handshake can take up to stm32_ack_timeout_s,
        # and odometry / the watchdog tick must keep running meanwhile.
        r = self.core.request_reset()
        res.success = bool(r["ok"])
        res.message = r.get("reason") or ""
        return res

    def tick(self):
        now = time.monotonic()
        # No odometry = we cannot confirm the robot is stopped: report it as moving.
        speed = self.speed if self.last_odom and now - self.last_odom < self.odom_timeout else 1.0
        with self.lock:
            self.core.tick(now, speed, self.moving_threshold)
            active = self.core.active
            snap = self.core.snapshot()
        if active:
            self.cmd_pub.publish(Twist())  # keep asserting zero while latched
        self.state_pub.publish(String(data=json.dumps(snap)))


def main():
    rclpy.init()
    node = SafetySupervisorNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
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
