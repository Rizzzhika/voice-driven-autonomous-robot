"""robot_state_publisher with the robot's URDF: publishes every fixed sensor TF.

    ros2 launch robot_description description.launch.py
    ros2 launch robot_description description.launch.py lidar_z:=0.17 cam_pitch:=0.1

robot.launch.py includes this (description:=true, the default) and then tells lidar.launch.py
and dashboard.launch.py not to publish their own static TFs, so each frame has one publisher.
Also publishes /robot_description (for RViz's RobotModel display).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# xacro argument -> default (the defaults in robot.urdf.xacro are the real defaults; these mirror them)
MOUNT_ARGS = {
    "lidar_x": "0.06", "lidar_y": "0.0", "lidar_z": "0.135", "lidar_yaw": "3.14159",
    "cam_x": "0.06", "cam_y": "-0.07", "cam_z": "0.114", "cam_pitch": "-0.10",
    "imu_x": "0.0", "imu_y": "0.0", "imu_z": "0.08",
    "us_x": "0.125", "us_z": "0.072",
}


def generate_launch_description():
    xacro_file = os.path.join(get_package_share_directory("robot_description"), "urdf", "robot.urdf.xacro")
    cmd = ["xacro ", xacro_file]
    for name in MOUNT_ARGS:
        cmd += [f" {name}:=", LaunchConfiguration(name)]
    robot_description = ParameterValue(Command(cmd), value_type=str)
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=default) for name, default in MOUNT_ARGS.items()]
        + [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            Node(package="robot_state_publisher", executable="robot_state_publisher", name="robot_state_publisher",
                 output="screen",
                 parameters=[{"robot_description": robot_description,
                              "use_sim_time": LaunchConfiguration("use_sim_time")}]),
        ]
    )
