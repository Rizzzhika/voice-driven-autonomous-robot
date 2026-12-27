"""THE launch file for the whole robot (Raspberry Pi 4, ROS 2 Humble).

    ros2 launch robot_bringup robot.launch.py mode:=mapping      # build the map (LiDAR + slam_toolbox + Nav2)
    ros2 launch robot_bringup robot.launch.py                    # navigate on ~/maps/map.yaml (AMCL + Nav2)
    ros2 launch robot_bringup robot.launch.py camera:=test       # no camera: test pattern
    ros2 launch robot_bringup robot.launch.py camera:=usb        # USB webcam
    ros2 launch robot_bringup robot.launch.py lidar_baud:=115200 # an older RPLIDAR A2M8
    ros2 launch robot_bringup robot.launch.py nav:=none          # no navigation (drive with teleop)
    ros2 launch robot_bringup robot.launch.py lidar:=false       # no LiDAR: nav_lite (straight lines, ultrasonic stop)
    ros2 launch robot_bringup robot.launch.py hardware:=mock     # NO hardware: robot_mock simulates motors,
                                                                 # odometry, LiDAR, ultrasonic and AprilTags

Starts
    robot_description   URDF -> robot_state_publisher: every fixed sensor TF        (description:=true)
    stm32_bridge        USB to the STM32: /cmd_vel -> motors, /odom, ultrasonic, E-stop handshake  (hardware:=real)
    robot_mock          the same topics, simulated (no STM32, LiDAR, IMU or camera)   (hardware:=mock)
    lidar.launch.py     RPLIDAR A2 -> /scan, TF base_link -> laser           (lidar:=true)
    mpu6050             GY-521 IMU on the Pi's I2C -> /imu/data_raw, TF base_link -> imu_link   (imu:=true)
    nav2.launch.py      slam_toolbox (mode:=mapping) or map_server + AMCL, and Nav2   (nav:=nav2)
    nav_lite            navigate_to_pose without LiDAR                       (nav:=lite)
    static TFs          only with description:=false (then the old static_transform_publishers are used)
    dashboard.launch.py camera + AprilTags + MediaMTX + task_manager + safety_supervisor + gateway
                        (with require_stm32_ack:=true, so an E-stop reset waits for the STM32)

Velocity chain:  nav_lite / Nav2 / teleop -> /cmd_vel_unsafe -> safety_supervisor -> /cmd_vel -> stm32_bridge
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration

PASS_THROUGH = ["mode", "camera", "picam_backend", "device", "encoder", "tag_size",
                "cam_x", "cam_y", "cam_z", "cam_pitch", "places_file"]
# sensor mount positions handed to the URDF (robot_description/urdf/robot.urdf.xacro)
MOUNT_ARGS = ["lidar_x", "lidar_z", "lidar_yaw", "cam_x", "cam_y", "cam_z", "cam_pitch",
              "imu_x", "imu_z", "us_x", "us_z"]


def setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    share = get_package_share_directory("robot_bringup")
    robot_yaml = os.path.join(share, "config", "robot.yaml")
    nav = arg("nav")
    lidar = arg("lidar") == "true"
    if nav == "auto":
        nav = "nav2" if lidar else "lite"
    if nav == "nav2" and not lidar:
        nav = "lite"
    mock = arg("hardware") == "mock"
    description = arg("description") == "true"
    static_tf = "false" if description else "true"      # one publisher per frame
    us_scan = arg("ultrasonic_scan")
    us_scan = (not lidar) if us_scan == "auto" else us_scan == "true"   # only one /scan publisher
    dash_args = {k: arg(k) for k in PASS_THROUGH}
    if mock and dash_args["camera"] == "picam":
        dash_args["camera"] = "test"                    # no Pi camera in simulation

    actions = []
    if description:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory("robot_description"), "launch", "description.launch.py")),
            launch_arguments={k: arg(k) for k in MOUNT_ARGS}.items()))

    if mock:
        # Simulated base + sensors: same topics and frames as stm32_bridge + rplidar + camera tags.
        actions.append(Node(package="robot_mock", executable="mock_base", name="mock_base", output="screen",
                            parameters=[{"publish_scan": lidar or us_scan,
                                         "lidar_x": float(arg("lidar_x")), "lidar_yaw": float(arg("lidar_yaw")),
                                         "us_x": float(arg("us_x")),
                                         "places_file": os.path.expanduser(arg("places_file")),
                                         "world": arg("mock_world")}]))
    else:
        actions.append(Node(package="stm32_bridge", executable="stm32_bridge", name="stm32_bridge", output="screen",
                            parameters=[robot_yaml, {"port": arg("port"), "publish_scan": us_scan}]))
    if not description:
        actions.append(Node(package="tf2_ros", executable="static_transform_publisher", name="ultrasonic_tf",
                            arguments=["--x", arg("us_x"), "--y", "0", "--z", arg("us_z"),
                                       "--frame-id", "base_link", "--child-frame-id", "ultrasonic_link"]))
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "dashboard.launch.py")),
        launch_arguments={**dash_args, "require_stm32_ack": "false" if mock else "true",
                          "publish_static_tf": static_tf, "apriltag": "false" if mock else "true"}.items()))

    if arg("imu") == "true" and not mock:
        actions.append(Node(package="robot_imu", executable="mpu6050", name="mpu6050", output="screen",
                            parameters=[{"flip_z": arg("imu_flip") == "true", "bus": int(arg("imu_bus")),
                                         "rate_hz": 50.0}]))   # only the turn rate is used
        if not description:
            actions.append(Node(package="tf2_ros", executable="static_transform_publisher", name="imu_tf",
                                arguments=["--frame-id", "base_link", "--child-frame-id", "imu_link"]))
    if lidar and not mock:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, "launch", "lidar.launch.py")),
            launch_arguments={"port": arg("lidar_port"), "baud": arg("lidar_baud"), "lidar_x": arg("lidar_x"),
                              "lidar_z": arg("lidar_z"), "lidar_yaw": arg("lidar_yaw"),
                              "publish_static_tf": static_tf}.items()))
    if nav == "lite":
        actions.append(Node(package="nav_lite", executable="nav_lite", name="nav_lite", output="screen",
                            parameters=[robot_yaml]))
    elif nav == "nav2":
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, "launch", "nav2.launch.py")),
            launch_arguments={"mode": arg("mode"), "map": arg("map")}.items()))
    else:
        actions.append(LogInfo(msg="nav:=none — no navigation; drive with: ros2 run teleop_twist_keyboard "
                                   "teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_unsafe"))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("hardware", default_value="real", choices=["real", "mock"],
                              description="mock = no robot needed: robot_mock simulates base and sensors"),
        DeclareLaunchArgument("mock_world", default_value="default",
                              description="robot_mock world: default (6 x 4 m lab with the 12 tags) or empty"),
        DeclareLaunchArgument("description", default_value="true", choices=["true", "false"],
                              description="publish the sensor TFs from the URDF (robot_description)"),
        DeclareLaunchArgument("imu_x", default_value="0.0", description="IMU, m in front of robot centre"),
        DeclareLaunchArgument("imu_z", default_value="0.08", description="IMU height above the floor, m"),
        DeclareLaunchArgument("nav", default_value="auto", choices=["auto", "nav2", "lite", "none"],
                              description="auto = nav2 with the LiDAR, lite without"),
        DeclareLaunchArgument("lidar", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("imu", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("imu_bus", default_value="3",
                              description="I2C bus: 3 = SDA pin 7 / SCL pin 29 (dtoverlay=i2c3), 1 = pins 3/5"),
        DeclareLaunchArgument("imu_flip", default_value="false", choices=["true", "false"],
                              description="true if the GY-521 is mounted chip-down"),
        DeclareLaunchArgument("lidar_port", default_value="auto", description="auto = /dev/rplidar or /dev/ttyUSB0"),
        DeclareLaunchArgument("lidar_baud", default_value="256000", choices=["115200", "256000"],
                              description="match the switch on the LiDAR's USB adapter"),
        DeclareLaunchArgument("lidar_x", default_value="0.06", description="LiDAR centre, m in front of robot centre"),
        DeclareLaunchArgument("lidar_z", default_value="0.135", description="LiDAR scan height, m"),
        DeclareLaunchArgument("lidar_yaw", default_value="3.14159", description="rad: where the LiDAR CABLE points. back 3.14159, front 0, left 1.5708, right -1.5708"),
        DeclareLaunchArgument("map", default_value="~/maps/map.yaml", description="saved map for navigation"),
        DeclareLaunchArgument("port", default_value="auto", description="STM32 serial port, auto = detect"),
        DeclareLaunchArgument("ultrasonic_scan", default_value="auto", choices=["auto", "true", "false"],
                              description="ultrasonic as /scan; auto = only without the LiDAR"),
        DeclareLaunchArgument("us_x", default_value="0.125", description="ultrasonic sensor, m in front of centre"),
        DeclareLaunchArgument("us_z", default_value="0.072", description="ultrasonic sensor height, m"),
        # passed through to dashboard.launch.py
        DeclareLaunchArgument("mode", default_value="navigation", choices=["navigation", "mapping"]),
        DeclareLaunchArgument("camera", default_value="picam", choices=["picam", "usb", "test"]),
        DeclareLaunchArgument("picam_backend", default_value="auto", choices=["auto", "libcamera", "legacy"]),
        DeclareLaunchArgument("device", default_value="/dev/video0"),
        DeclareLaunchArgument("encoder", default_value="v4l2h264enc", choices=["v4l2h264enc", "x264enc"]),
        DeclareLaunchArgument("tag_size", default_value="0.04", description="tag black square, m (40 mm print)"),
        DeclareLaunchArgument("cam_x", default_value="0.06"),
        DeclareLaunchArgument("cam_y", default_value="-0.07"),
        DeclareLaunchArgument("cam_z", default_value="0.114"),
        DeclareLaunchArgument("cam_pitch", default_value="-0.10"),
        DeclareLaunchArgument("places_file", default_value="~/robot_places.yaml"),
        OpaqueFunction(function=setup),
    ])
