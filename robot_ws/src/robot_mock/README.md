# robot_mock

Mock hardware with the same ROS interface as `stm32_bridge` + `rplidar_ros` + the camera AprilTag detector, so the whole stack (safety, SLAM, Nav2, places, tasks, dashboard, voice) runs without the robot.

```bash
ros2 launch robot_bringup robot.launch.py hardware:=mock mode:=mapping   # the usual way
ros2 run robot_mock mock_base --ros-args -p world:=empty                 # node on its own
ros2 topic pub --once /mock/press_estop std_msgs/msg/Bool "{data: true}" # press the "red button"
```

- **Motion:** `/cmd_vel` → unicycle model with acceleration limits, a 0.5 s command timeout, the `/safety/motor_enable` gate, and collisions with walls. Publishes `/odom` and `odom → base_link` at 20 Hz. Odometry is perfect.
- **Sensors (10 Hz):**
  - `/scan`: 360 beams, 12 m range, 1 cm noise, frame `laser`
  - `/ultrasonic/range`: ±7.5° cone, 4 m range
  - `/apriltag/detections`: same JSON as `apriltag_detector`, plus `odom → tag_<id>` TF for each tag the simulated camera sees (53.5° field of view, 1.5 m, facing, line of sight)
- **Safety handshake:** publishes `/safety/controller_ok`, `/safety/physical_estop` and `/safety/stm32_latched` like the STM32.
- **World** (`robot_mock/world.py`): `default` is a 6 × 4 m lab, x from −1 to 5 and y from −2 to 2, with two boxes and the 12 tags from `apriltag_landmarks_printable.pdf` on the walls (Home, tag 11, behind the start). `empty` is 20 × 20 m with no tags.

Parameters: `world`, `publish_scan`, `lidar_x`, `lidar_yaw`, `us_x`, `cam_x`, `camera_hfov_deg`, `tag_max_range_m`, `max_linear`, `max_angular`, `max_accel`, `cmd_timeout_s`, `start_x`, `start_y`, `start_yaw`.
