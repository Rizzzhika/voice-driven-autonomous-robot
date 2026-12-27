"""ROS 2 <-> STM32 motor controller bridge (USB serial, see protocol.py).

    Nav2 / nav_lite / teleop -> /cmd_vel_unsafe -> safety_supervisor -> /cmd_vel -> THIS -> STM32 -> L298N

Topics
  sub  /cmd_vel                 geometry_msgs/Twist   gated by safety_supervisor
  sub  /safety/motor_enable     std_msgs/Bool (latched)  false = latch the STM32 stopped
  pub  /odom                    nav_msgs/Odometry     + TF odom -> base_link
                                (no encoders: ESTIMATED from the motor power the STM32 reports)
  pub  /safety/physical_estop   std_msgs/Bool         E-stop button on the robot is pressed
  pub  /safety/stm32_latched    std_msgs/Bool         STM32 latch state (reset handshake)
  pub  /safety/controller_ok    std_msgs/Bool         STM32 connected and answering
  pub  /ultrasonic/range        sensor_msgs/Range     HC-SR04
  pub  /scan                    sensor_msgs/LaserScan the same reading as a narrow scan, so the
                                dashboard draws it (turn off with publish_scan:=false once a LiDAR
                                publishes /scan)
  pub  /stm32/status            std_msgs/String       JSON diagnostics, 5 Hz
Client
  /safety/estop  std_srvs/Trigger  called if the STM32 latched by itself and the supervisor missed it
"""

from __future__ import annotations

import json
import math
import threading
import time

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan, Range
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from stm32_bridge import protocol as P
from stm32_bridge.kinematics import DriveModel, Odometry2D

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
ST_VID = 0x0483   # STMicroelectronics (ST-LINK virtual COM port)


def find_port(preferred: str) -> str | None:
    import os

    if preferred and preferred != "auto":
        return preferred
    try:
        from serial.tools import list_ports

        for p in list_ports.comports():
            if p.vid == ST_VID:
                return p.device
    except Exception:
        pass
    for dev in ("/dev/stm32", "/dev/ttyACM0"):
        if os.path.exists(dev):
            return dev
    return None


class Stm32Bridge(Node):
    def __init__(self):
        super().__init__("stm32_bridge")
        p = self.declare_parameter
        self.port_param = p("port", "auto").value
        self.baud = p("baud", 115200).value
        self.use_encoders = p("use_encoders", False).value
        # single-channel wheel speed sensors: real distance for odometry (motors stay open-loop)
        self.use_speed_sensors = p("use_speed_sensors", True).value
        self.ticks_per_rev = float(p("ticks_per_rev", 40.0).value)   # replaced by the STM32's own value
        self.last_ticks = None
        # gyro (robot_imu) measures turning; skid-steer wheels slip too much for that
        self.use_imu = p("use_imu", True).value
        self.imu_timeout = p("imu_timeout_s", 0.5).value   # the Pi delivers ~25 Hz under load
        self.imu_dyaw = 0.0                # gyro yaw integrated since the last STM32 frame
        self.imu_last = None               # monotonic time of the last IMU sample
        self.imu_ok_logged = None
        self.model = DriveModel(
            track_width=p("track_width", 0.13).value,
            wheel_radius=p("wheel_radius", 0.03).value,
            track_scale=p("track_scale", 1.6).value,
            max_wheel_speed=p("max_wheel_speed", 0.35).value,
            min_duty=p("min_duty", 0.35).value,
            max_duty=p("max_duty", 0.6).value,
            turn_min_duty=p("turn_min_duty", 0.5).value,
        )
        self.max_linear = p("max_linear", 0.30).value
        self.max_angular = p("max_angular", 2.0).value
        self.cmd_timeout = p("cmd_timeout_s", 0.5).value
        self.odom_frame = p("odom_frame", "odom").value
        self.base_frame = p("base_frame", "base_link").value
        self.publish_tf = p("publish_tf", True).value
        self.range_frame = p("range_frame", "ultrasonic_link").value
        self.range_fov = p("range_fov", 0.26).value          # HC-SR04 ~15 degrees
        self.range_max = p("range_max", 4.0).value
        self.publish_scan = p("publish_scan", True).value
        self.reset_timeout = p("reset_timeout_s", 3.0).value
        rate = p("rate_hz", 20.0).value

        self.lock = threading.Lock()
        self.ser = None
        self.port = None
        self.parser = P.Parser()
        self.state: P.State | None = None
        self.info: P.Info | None = None
        self.last_state_t = 0.0
        self.last_ms = None
        self.odom = Odometry2D()
        self.cmd = (0.0, 0.0)
        self.cmd_t = 0.0
        self.motor_enable = None           # unknown until safety_supervisor speaks: treat as disabled
        self.reset_deadline = 0.0          # >0 while we are asking the STM32 to clear its latch
        self.self_latch_reported = False
        self.n_state = 0
        self.connect_msg_t = 0.0

        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.phys_pub = self.create_publisher(Bool, "/safety/physical_estop", 10)
        self.latched_pub = self.create_publisher(Bool, "/safety/stm32_latched", 10)
        self.ok_pub = self.create_publisher(Bool, "/safety/controller_ok", 10)
        self.range_pub = self.create_publisher(Range, "/ultrasonic/range", qos_profile_sensor_data)
        self.scan_pub = (self.create_publisher(LaserScan, p("scan_topic", "/scan").value, qos_profile_sensor_data)
                         if self.publish_scan else None)
        self.status_pub = self.create_publisher(String, "/stm32/status", 10)
        self.tf = TransformBroadcaster(self) if self.publish_tf else None
        self.estop_cli = self.create_client(Trigger, "/safety/estop")

        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        if self.use_imu:
            self.create_subscription(Imu, "/imu/data_raw", self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Bool, "/safety/motor_enable", self.on_enable, LATCHED)
        self.create_timer(1.0 / rate, self.tick)
        self.create_timer(0.2, self.publish_status)

        self.running = True
        self.reader = threading.Thread(target=self.read_loop, daemon=True)
        self.reader.start()
        mode = ("closed-loop (encoders)" if self.use_encoders else
                "open-loop motors, odometry from wheel speed sensors" if self.use_speed_sensors else
                "open-loop (no encoders, odometry is estimated)")
        self.get_logger().info(f"stm32_bridge started: {mode}")

    # ------------------------------------------------------------------ serial
    def connect(self) -> bool:
        import serial

        dev = find_port(self.port_param)
        if dev is None:
            return False
        try:
            s = serial.Serial(dev, self.baud, timeout=0.05)
            time.sleep(0.05)
            s.reset_input_buffer()
        except Exception as e:
            now = time.monotonic()
            if now - self.connect_msg_t > 10:
                self.get_logger().warn(f"cannot open {dev}: {e} (is the user in the 'dialout' group?)")
                self.connect_msg_t = now
            return False
        with self.lock:
            self.ser, self.port = s, dev
            self.parser = P.Parser()
            self.last_ms = None
        self.write(P.ping())
        if self.motor_enable:
            # The supervisor already allows motion: clear a latch left from before we connected
            # (STM32 boot, an earlier session). A pressed button still keeps it latched.
            self.reset_deadline = time.monotonic() + self.reset_timeout
            self._reset_logged = False
        self.get_logger().info(f"connected to STM32 on {dev}")
        return True

    def write(self, data: bytes):
        s = self.ser
        if s is None:
            return
        try:
            s.write(data)
        except Exception as e:
            self.get_logger().error(f"serial write failed: {e}")
            self.drop()

    def drop(self):
        with self.lock:
            s, self.ser = self.ser, None
            self.state = None
        if s is not None:
            try:
                s.close()
            except Exception:
                pass
            self.get_logger().error("STM32 disconnected — motors are stopped by its 300 ms timeout; retrying")

    def read_loop(self):
        while self.running:
            if self.ser is None:
                if not self.connect():
                    now = time.monotonic()
                    if now - self.connect_msg_t > 10:
                        self.get_logger().warn("waiting for the STM32 on USB…")
                        self.connect_msg_t = now
                    time.sleep(1.0)
                continue
            try:
                s = self.ser
                data = s.read(max(256, s.in_waiting))   # everything waiting, not just 256 bytes
            except Exception:
                self.drop()
                continue
            # Act on the NEWEST state only. The STM32 sends 50 states/s; handling each one (odometry,
            # TF, topics) can fall behind on a busy Pi, and then the bridge acts on seconds-old
            # data (a reset looked unconfirmed for ~3 s). Skipping is safe: tick counts are
            # cumulative and each state carries its own millisecond timestamp. A button press in
            # any skipped state is still reported.
            latest, pin_seen = None, False
            for t, payload in self.parser.feed(data):
                msg = P.decode(t, payload)
                if isinstance(msg, P.State):
                    latest = msg
                    pin_seen = pin_seen or msg.has(P.FLAG_ESTOP_PIN)
                elif isinstance(msg, P.Info):
                    self.on_info(msg)
            if latest is not None:
                self.on_state(latest)
                if pin_seen and not latest.has(P.FLAG_ESTOP_PIN):
                    self.phys_pub.publish(Bool(data=True))

    # ------------------------------------------------------------------ from STM32
    def on_info(self, info: P.Info):
        self.info = info
        open_loop = bool(info.boot_flags & P.FLAG_OPEN_LOOP)
        self.get_logger().info(f"STM32 firmware {info.version}, {'open-loop' if open_loop else 'encoders'}, "
                               f"{info.control_hz} Hz control loop")
        if open_loop and self.use_encoders:
            self.get_logger().error("use_encoders is true but the firmware was built without encoders")
        if not open_loop and not self.use_encoders:
            self.get_logger().warn("firmware has encoders enabled; set use_encoders: true to use them")
        if info.cpr > 0:
            self.ticks_per_rev = float(info.cpr)
        if self.use_speed_sensors and not self.use_encoders and info.cpr > 200:
            self.get_logger().warn(f"use_speed_sensors is true but the STM32 reports {info.cpr:.0f} counts/rev; "
                                   "is it the speed-sensor firmware (1.2+)?")
        if info.boot_flags & P.FLAG_WDG_RESET:
            self.get_logger().warn("STM32 was reset by its watchdog")

    def on_state(self, st: P.State):
        now = time.monotonic()
        with self.lock:
            dt = 0.0 if self.last_ms is None else ((st.ms - self.last_ms) & 0xFFFFFFFF) / 1000.0
            self.last_ms = st.ms
            self.state, self.last_state_t = st, now
            self.n_state += 1
            n = self.n_state

        ticks = (st.ticks_left, st.ticks_right)
        prev, self.last_ticks = self.last_ticks, ticks
        if self.use_encoders or self.use_speed_sensors:
            # distance from counted ticks: exact over time, even if the motor model is off
            m_per_tick = 2.0 * math.pi * self.model.wheel_radius / max(self.ticks_per_rev, 1.0)
            dl = dr = 0.0
            if prev is not None and dt > 0:
                dl, dr = (ticks[0] - prev[0]) * m_per_tick, (ticks[1] - prev[1]) * m_per_tick
                if max(abs(dl), abs(dr)) > 0.2:       # STM32 restarted (ticks back to 0): skip
                    dl = dr = 0.0
            vl, vr = (dl / dt, dr / dt) if dt > 0 else (0.0, 0.0)
        else:
            vl, vr = self.model.duty_to_speed(st.duty_left), self.model.duty_to_speed(st.duty_right)
        lin, ang = self.model.body_twist(vl, vr)
        with self.lock:
            imu_fresh = self.use_imu and self.imu_last is not None and now - self.imu_last < self.imu_timeout
            dyaw, self.imu_dyaw = self.imu_dyaw, 0.0
        if imu_fresh and dt > 0:
            ang = dyaw / dt
            if prev is not None and ticks == prev and abs(ang) < 0.03:
                ang = 0.0                    # parked: don't let leftover gyro drift turn the map
        if imu_fresh != self.imu_ok_logged and self.use_imu:
            if imu_fresh:
                self.get_logger().info("IMU gyro in use for turning")
            elif self.imu_ok_logged is not None:
                self.get_logger().warn("IMU silent: turning estimated from the wheels")
            self.imu_ok_logged = imu_fresh
        self.odom.update(lin, ang, dt)                 # integrate EVERY state (exact distance)
        t_pub = time.monotonic()
        if t_pub - getattr(self, "_odom_pub_t", 0.0) >= 0.05:   # but publish at most 20 Hz:
            self._odom_pub_t = t_pub                    # five nodes subscribe; the Pi 4 was at ~98 % CPU
            self.publish_odom()

        latched = st.has(P.FLAG_ESTOP_LATCHED)
        t_now = time.monotonic()                                  # 10 Hz by the clock (states arrive in batches),
        if t_now - getattr(self, "_safety_pub_t", 0.0) >= 0.1 or latched != getattr(self, "_last_latched", None):
            self._safety_pub_t = t_now                            # and at once on a latch change
            self._last_latched = latched                          # (the reset handshake waits for it)
            self.publish_range(st.range_m)
            self.phys_pub.publish(Bool(data=st.has(P.FLAG_ESTOP_PIN)))
            self.latched_pub.publish(Bool(data=latched))
        elif st.has(P.FLAG_ESTOP_PIN):                           # never let a press slip by
            self.phys_pub.publish(Bool(data=True))

    def on_imu(self, m: Imu):
        t = time.monotonic()
        with self.lock:
            if self.imu_last is not None and t - self.imu_last < 0.5:
                self.imu_dyaw += m.angular_velocity.z * (t - self.imu_last)
            self.imu_last = t

    def publish_odom(self):
        stamp = self.get_clock().now().to_msg()
        o = self.odom
        qz, qw = math.sin(o.theta / 2), math.cos(o.theta / 2)
        m = Odometry()
        m.header.stamp = stamp
        m.header.frame_id = self.odom_frame
        m.child_frame_id = self.base_frame
        m.pose.pose.position.x, m.pose.pose.position.y = o.x, o.y
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = qz, qw
        m.twist.twist.linear.x, m.twist.twist.angular.z = o.linear, o.angular
        # open-loop estimate: large uncertainty
        var_xy, var_th = (0.01, 0.02) if self.use_encoders else (0.03, 0.1) if self.use_speed_sensors else (0.25, 0.5)
        if self.imu_ok_logged:
            var_th = min(var_th, 0.02)
        m.pose.covariance[0] = m.pose.covariance[7] = var_xy
        m.pose.covariance[35] = var_th
        m.twist.covariance[0] = var_xy
        m.twist.covariance[35] = var_th
        self.odom_pub.publish(m)
        if self.tf:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x, t.transform.translation.y = o.x, o.y
            t.transform.rotation.z, t.transform.rotation.w = qz, qw
            self.tf.sendTransform(t)

    def publish_range(self, r):
        if r is None:
            return                     # no sensor reading: publish nothing rather than a fake value
        stamp = self.get_clock().now().to_msg()
        m = Range()
        m.header.stamp = stamp
        m.header.frame_id = self.range_frame
        m.radiation_type = Range.ULTRASOUND
        m.field_of_view = self.range_fov
        m.min_range, m.max_range = 0.02, self.range_max
        # "Nothing in range" is sent as max_range (not inf): Nav2's range layer clears the cone
        # only on a max reading. A median of the last 3 readings drops single bad echoes (an
        # angled box read 51 -> 165 -> 20 cm), so Nav2 doesn't swerve at phantoms. The STM32's
        # own 20 cm forward block still uses every raw reading.
        hist = getattr(self, "_range_hist", [])
        hist = (hist + [min(r, self.range_max)])[-3:]
        self._range_hist = hist
        m.range = float(sorted(hist)[len(hist) // 2])
        self.range_pub.publish(m)
        if self.scan_pub:
            s = LaserScan()
            s.header = m.header
            n = 7
            s.angle_min, s.angle_max = -self.range_fov / 2, self.range_fov / 2
            s.angle_increment = self.range_fov / (n - 1)
            s.range_min, s.range_max = 0.02, self.range_max
            s.ranges = [m.range] * n
            self.scan_pub.publish(s)

    # ------------------------------------------------------------------ from ROS
    def on_cmd(self, msg: Twist):
        lin = max(-self.max_linear, min(self.max_linear, msg.linear.x))
        ang = max(-self.max_angular, min(self.max_angular, msg.angular.z))
        with self.lock:
            self.cmd, self.cmd_t = (lin, ang), time.monotonic()

    def on_enable(self, msg: Bool):
        was = self.motor_enable
        self.motor_enable = bool(msg.data)
        if self.motor_enable and was is not True:
            self.reset_deadline = time.monotonic() + self.reset_timeout   # start the reset handshake
            self.self_latch_reported = False
            self._reset_logged = False
            self.get_logger().info(f"motor_enable=true -> asking the STM32 to clear its latch "
                                   f"(for {self.reset_timeout:.1f} s)")
        if not self.motor_enable:
            self.reset_deadline = 0.0
            self.write(P.estop())                       # act now, don't wait for the next tick
            self.get_logger().warn("motor_enable=false -> STM32 E-stop latched")

    def tick(self):
        now = time.monotonic()
        with self.lock:
            st, last_t = self.state, self.last_state_t
            (lin, ang), cmd_t = self.cmd, self.cmd_t
        connected = self.ser is not None and st is not None and now - last_t < 0.5
        self.ok_pub.publish(Bool(data=connected))
        if not connected and now - getattr(self, "_idle_odom_t", 0.0) > 0.1:
            # No STM32 (unplugged, rebooting, or not wired yet): the wheels can't move, so keep
            # publishing the last pose as stationary at 10 Hz. That keeps odom -> base_link alive,
            # so SLAM/AMCL, the map and the dashboard keep working with only the LiDAR.
            self._idle_odom_t = now
            self.odom.linear = self.odom.angular = 0.0
            self.publish_odom()
        if self.ser is None:
            return

        if self.motor_enable is None:
            # The safety supervisor hasn't spoken yet. Send nothing: with no commands the STM32
            # keeps the motors off by itself (300 ms timeout). Sending an E-stop here latched the
            # STM32 at every start-up, racing the supervisor's first "enabled" message.
            return
        if not self.motor_enable:
            self.write(P.estop())
            return

        latched = st is not None and st.has(P.FLAG_ESTOP_LATCHED)
        if latched:
            if self.reset_deadline and now < self.reset_deadline:
                self.write(P.estop_reset())             # handshake: supervisor asked for a reset
                if not getattr(self, "_reset_logged", True):
                    self._reset_logged = True
                    self.get_logger().info("sending E-stop reset to the STM32")
            elif not self.self_latch_reported and not (st and st.has(P.FLAG_ESTOP_PIN)):
                # latched on its own (button pressed too briefly to see?) -> make the supervisor latch too
                self.self_latch_reported = True
                if self.estop_cli.service_is_ready():
                    self.estop_cli.call_async(Trigger.Request())
                self.get_logger().warn("STM32 latched its E-stop by itself -> latching the safety supervisor")
            return
        self.reset_deadline = 0.0

        if now - cmd_t > self.cmd_timeout:
            lin = ang = 0.0
        if self.use_encoders:
            self.write(P.vel(*self.model.twist_to_wheel_radps(lin, ang)))
        else:
            self.write(P.pwm(*self.model.twist_to_duty(lin, ang)))

    def publish_status(self):
        st = self.state
        d = {
            "connected": self.ser is not None and st is not None,
            "port": self.port,
            "firmware": self.info.version if self.info else None,
            "motor_enable": self.motor_enable,
        }
        if st:
            d.update({
                "flags": st.flag_names(),
                "duty": [round(st.duty_left, 3), round(st.duty_right, 3)],
                "ticks": [st.ticks_left, st.ticks_right],
                "range_m": None if st.range_m is None else (None if math.isinf(st.range_m) else round(st.range_m, 3)),
                "odom": [round(self.odom.x, 3), round(self.odom.y, 3), round(self.odom.theta, 3)],
                "bad_frames": self.parser.bad_frames,
            })
        self.status_pub.publish(String(data=json.dumps(d)))

    def destroy_node(self):
        self.running = False
        if self.ser is not None:
            try:
                self.ser.write(P.pwm(0, 0))
            except Exception:
                pass
        super().destroy_node()


def main():
    rclpy.init()
    node = Stm32Bridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
