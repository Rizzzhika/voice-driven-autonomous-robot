"""RPLIDAR A2 driver + its mount position on the robot.

    ros2 launch robot_bringup lidar.launch.py                         # this robot's A2M12, 256000 baud
    ros2 launch robot_bringup lidar.launch.py baud:=115200            # an older A2M8 (adapter switch on 115200)
    ros2 launch robot_bringup lidar.launch.py port:=/dev/ttyUSB0

Publishes /scan (frame "laser") and the static TF base_link -> laser.
robot.launch.py includes this file when lidar:=true (the default).

Mount: the LiDAR's centre is lidar_x metres in front of the robot's centre and lidar_z metres
above the floor. lidar_yaw (radians) is the direction the LiDAR's CABLE points on the robot: the
driver's ROS X axis points to the cable side (rplidar_ros/rplidar_A2.png). Back 3.14159 (this
robot), front 0, left 1.5708, right -1.5708. Confirm with sensor_check.py lidar, box in FRONT
and then on the LEFT.
"""

import os

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    try:
        prefix = get_package_prefix("rplidar_ros")
    except Exception:
        return [LogInfo(msg="rplidar_ros is not installed: sudo apt install ros-humble-rplidar-ros")]
    # the executable was renamed between driver releases
    exe = "rplidar_node"
    if not os.path.exists(os.path.join(prefix, "lib", "rplidar_ros", exe)):
        exe = "rplidar_composition"

    port = arg("port")
    if port == "auto":
        port = "/dev/rplidar" if os.path.exists("/dev/rplidar") else "/dev/ttyUSB0"

    actions = [
        Node(package="rplidar_ros", executable=exe, name="rplidar", output="screen",
             parameters=[{
                 "serial_port": port,
                 "serial_baudrate": int(arg("baud")),
                 "frame_id": "laser",
                 "inverted": False,
                 "angle_compensate": True,
             }]),
    ]
    if arg("publish_static_tf") == "true":   # robot.launch.py sets false: robot_description publishes it
        actions.append(
            Node(package="tf2_ros", executable="static_transform_publisher", name="lidar_tf",
                 arguments=["--x", arg("lidar_x"), "--y", "0", "--z", arg("lidar_z"), "--yaw", arg("lidar_yaw"),
                            "--frame-id", "base_link", "--child-frame-id", "laser"]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="auto", description="auto = /dev/rplidar, else /dev/ttyUSB0"),
        DeclareLaunchArgument("baud", default_value="256000", choices=["115200", "256000"],
                              description="must match the switch on the USB adapter (A2M8 115200, A2M12 256000)"),
        DeclareLaunchArgument("lidar_x", default_value="0.06", description="m in front of the robot centre"),
        DeclareLaunchArgument("lidar_z", default_value="0.135", description="height of the scan plane, m"),
        DeclareLaunchArgument("lidar_yaw", default_value="3.14159", description="rad: where the LiDAR CABLE points. back 3.14159, front 0, left 1.5708, right -1.5708"),
        DeclareLaunchArgument("publish_static_tf", default_value="true", choices=["true", "false"],
                              description="false when robot_description (URDF) publishes base_link -> laser"),
        OpaqueFunction(function=setup),
    ])
