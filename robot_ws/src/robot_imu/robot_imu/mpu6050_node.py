"""ROS 2 node: MPU-6050 (GY-521) on the Pi's I2C -> /imu/data_raw (sensor_msgs/Imu, frame imu_link).

    ros2 run robot_imu mpu6050

At start-up the robot must stand still for ~2 s: the node measures the gyro's offset (bias) and
subtracts it. It re-measures by itself whenever the robot stands still for a while (wheels not
commanded is not known here, so it uses "gyro and accelerometer both quiet"), which keeps heading
drift low over long runs.

No orientation is published (orientation_covariance[0] = -1): the gyro rate is what the
stm32_bridge uses, to measure turning far better than the slipping wheels can.

Parameters
    bus (3), address (0x68), rate_hz (100), frame_id (imu_link)
    flip_z (false)  true if the board is mounted chip-down (upside down)
"""

from __future__ import annotations

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from robot_imu.mpu6050 import ADDR_DEFAULT, Mpu6050


class StillDetector:
    """Running bias estimate: average the gyro while it and the accelerometer are quiet."""

    def __init__(self, window: int = 100, gyro_quiet: float = 0.02, accel_quiet: float = 0.15):
        self.window, self.gq, self.aq = window, gyro_quiet, accel_quiet
        self.buf: list[tuple[float, float, float, float]] = []

    def add(self, gx, gy, gz, amag):
        """Returns (bx, by, bz) when `window` quiet samples in a row have been collected, else None."""
        if self.buf:
            mgx = sum(b[0] for b in self.buf) / len(self.buf)
            mgy = sum(b[1] for b in self.buf) / len(self.buf)
            mgz = sum(b[2] for b in self.buf) / len(self.buf)
            ma = sum(b[3] for b in self.buf) / len(self.buf)
            if (abs(gx - mgx) > self.gq or abs(gy - mgy) > self.gq or abs(gz - mgz) > self.gq
                    or abs(amag - ma) > self.aq):
                self.buf = []                       # moved: start again
        self.buf.append((gx, gy, gz, amag))
        if len(self.buf) >= self.window:
            n = len(self.buf)
            bias = (sum(b[0] for b in self.buf) / n, sum(b[1] for b in self.buf) / n,
                    sum(b[2] for b in self.buf) / n)
            self.buf = []
            return bias
        return None


class Mpu6050Node(Node):
    def __init__(self):
        super().__init__("mpu6050")
        p = self.declare_parameter
        self.bus_no = p("bus", 3).value
        self.address = p("address", ADDR_DEFAULT).value
        rate = p("rate_hz", 100.0).value
        self.frame_id = p("frame_id", "imu_link").value
        self.flip = -1.0 if p("flip_z", False).value else 1.0

        self.pub = self.create_publisher(Imu, "/imu/data_raw", qos_profile_sensor_data)
        self.dev: Mpu6050 | None = None
        self.bias = None                   # (bx, by, bz) rad/s; None = not calibrated yet
        self.still = StillDetector(window=int(rate * 2))   # 2 s of quiet
        self.errors = 0
        self.last_err_log = 0.0
        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info("MPU-6050 node started: keep the robot still for 2 s to calibrate the gyro")

    def open(self):
        try:
            dev = Mpu6050(self.bus_no, self.address)
            who = dev.who_am_i()
            if who not in (0x68, 0x70, 0x72, 0x98):       # MPU-6050 / 6500 / clones
                self.get_logger().warn(f"unexpected WHO_AM_I 0x{who:02X}: continuing anyway")
            dev.setup()
            self.dev = dev
            self.get_logger().info(f"MPU-6050 found on I2C bus {self.bus_no} at 0x{self.address:02X}")
        except Exception as e:
            self.dev = None
            self.log_err(f"no MPU-6050 on I2C bus {self.bus_no} at 0x{self.address:02X} ({e}). "
                         "Wiring: VCC pin 1, SDA pin 7, SCL pin 29, GND pin 9, and dtoverlay=i2c3 in "
                         f"/boot/firmware/config.txt. Check with: i2cdetect -y {self.bus_no}")

    def log_err(self, msg):
        now = time.monotonic()
        if now - self.last_err_log > 10.0:
            self.get_logger().error(msg)
            self.last_err_log = now

    def tick(self):
        if self.dev is None:
            self.open()
            if self.dev is None:
                return
        try:
            s = self.dev.read()
        except Exception as e:
            self.errors += 1
            self.log_err(f"I2C read failed ({e}); reconnecting")
            self.dev.close()
            self.dev = None
            return

        amag = math.sqrt(s.ax * s.ax + s.ay * s.ay + s.az * s.az)
        b = self.still.add(s.gx, s.gy, s.gz, amag)
        if b is not None:
            if self.bias is None:
                self.get_logger().info(f"gyro calibrated: bias z {math.degrees(b[2]):+.2f} deg/s")
            self.bias = b
        if self.bias is None:
            return                          # don't publish uncalibrated rates

        m = Imu()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.frame_id
        m.orientation_covariance[0] = -1.0
        m.angular_velocity.x = s.gx - self.bias[0]
        m.angular_velocity.y = (s.gy - self.bias[1]) * self.flip
        m.angular_velocity.z = (s.gz - self.bias[2]) * self.flip
        m.linear_acceleration.x = s.ax
        m.linear_acceleration.y = s.ay * self.flip
        m.linear_acceleration.z = s.az * self.flip
        for i in (0, 4, 8):
            m.angular_velocity_covariance[i] = 2.5e-5        # ~0.3 deg/s noise
            m.linear_acceleration_covariance[i] = 2.5e-3
        self.pub.publish(m)


def main():
    rclpy.init()
    node = Mpu6050Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.dev:
            node.dev.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
