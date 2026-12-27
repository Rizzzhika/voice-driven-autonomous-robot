# robot_description

URDF/Xacro model of the inspection robot (`urdf/robot.urdf.xacro`): a 0.20 × 0.17 m skid-steer chassis with four wheels, the RPLIDAR (`laser`), the GY-521 IMU (`imu_link`), the HC-SR04 (`ultrasonic_link`) and the Pi camera (`camera_link` → `camera_optical_frame`). `base_link` is on the floor under the robot's centre.

```bash
ros2 launch robot_description description.launch.py                  # robot_state_publisher
ros2 launch robot_description description.launch.py cam_pitch:=0.15   # override a mount position
xacro $(ros2 pkg prefix robot_description)/share/robot_description/urdf/robot.urdf.xacro | check_urdf /dev/stdin
```

`robot_bringup/robot.launch.py` includes it by default (`description:=true`) and passes its `lidar_*`, `cam_*`, `imu_*` and `us_*` arguments through.

**Measure on the real robot** (metres from the robot centre on the floor; x forward, y left, z up): `lidar_x`, `lidar_z`, `lidar_yaw`, `cam_x`, `cam_y`, `cam_z`, `cam_pitch`, `imu_x`, `imu_z`, `us_x`, `us_z`. Also check the chassis numbers `base_length`, `base_width`, `wheel_radius`, `track_width` and `wheelbase` against `robot.yaml`.
