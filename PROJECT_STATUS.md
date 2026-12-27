# Project status

Last updated: 2026-11-28. Code inspected, built and statically checked on the laptop **and on the Pi**. **The new ROS code has not been run**: runtime testing is your next step ([RUNNING.md](RUNNING.md)).

## 1. Packages

| Package | Status | Notes |
|---|---|---|
| `robot_bringup` | ✅ complete, **updated** | URDF + `hardware:=mock` switch; one publisher per TF frame; tag table from the PDF; 40 mm tags |
| `robot_description` | 🆕 **new** | URDF/Xacro: chassis, 4 wheels, LiDAR, camera (+ optical frame), IMU, ultrasonic |
| `robot_mock` | 🆕 **new** | Mock motors/odometry/LiDAR/ultrasonic/AprilTags/E-stop in a 6 × 4 m lab with the 12 tags |
| `task_manager` | ✅ complete, **updated** | `place_registry`: save/reload services, mark-here/delete topics, `samples`/`updated` fields. New `goto_place` CLI |
| `stm32_bridge` | ✅ complete (unchanged) | Real hardware abstraction; hardware-tested 2026-11-28 with firmware 1.5 |
| `robot_vision` | ✅ complete (I420 fix earlier today) | Live video tested on the Pi; tag detection not yet tested with the printed 40 mm tags |
| `robot_imu` | ✅ complete | Bus 3 (pins 7/29); not yet tested on hardware |
| `safety_supervisor`, `robot_gateway`, `nav_lite` | ✅ complete (unchanged) | |
| `voice_service` (laptop) | ✅ complete, **retrained** | All 12 tag names heard even before mapping (the dashboard sends the tag table); factory phrasings and machine-talk negatives added; "co bot"/"cobalt" aliases |
| `frontend` (laptop) | ✅ complete | Built; live video tested |
| `stm32_firmware` | ✅ **1.4 flashed** | New E-stop noise filter; `MAX_DUTY` can now be overridden by a test build |

Static checks run:
- `colcon build` of all 10 packages in a scratch copy: OK.
- `check_urdf` on the expanded Xacro: OK (10 links, root `base_link`).
- Every `robot.launch.py` combination (real/mock × mapping/navigation × LiDAR on/off) expanded without launching: every referenced executable exists, and there are no duplicate static TF publishers.
- Topic cross-check: every subscribed topic has a publisher, and the message types match.
- 48 unit tests pass, including the trained intent network on all 12 tag names (80 phrasings checked, 0 errors).

## 2. Files created and modified (this round)

**Created**
- `robot_ws/src/robot_description/`: `package.xml`, `setup.py`, `setup.cfg`, `resource/robot_description`, `robot_description/__init__.py`, `urdf/robot.urdf.xacro`, `launch/description.launch.py`, `README.md`
- `robot_ws/src/robot_mock/`: `package.xml`, `setup.py`, `setup.cfg`, `resource/robot_mock`, `robot_mock/__init__.py`, `robot_mock/world.py`, `robot_mock/mock_base_node.py`, `README.md`
- `robot_ws/src/task_manager/task_manager/goto_place.py`
- `robot_ws/src/robot_bringup/config/camera_info_template.yaml`
- `tests/test_mock_world.py`
- `INTEGRATION_GUIDE.md`, `RUNNING.md`, `PROJECT_STATUS.md`

**Modified**
- `robot_bringup/launch/robot.launch.py`: URDF include, `hardware`, `mock_world`, `description`, `imu_x`, `imu_z` arguments; mock wiring; `tag_size` 0.04
- `robot_bringup/launch/dashboard.launch.py`: `publish_static_tf` and `apriltag` switches; tag table sync of `~/robot_places.yaml`; `tag_size` 0.04
- `robot_bringup/launch/lidar.launch.py`: `publish_static_tf` switch
- `robot_bringup/config/places.yaml`: tag IDs 0–11 as in the PDF (**changed order**: PLC1 = 0 … Home = 11)
- `robot_bringup/config/dashboard.yaml`: `tag_size` 0.04, `max_detection_range_m` 1.5
- `robot_bringup/config/mapping.rviz`: RobotModel display
- `robot_bringup/package.xml`: depends on `robot_description`, `robot_mock`, `robot_vision`, `task_manager`, `safety_supervisor`, `robot_gateway`, `python3-yaml`
- `task_manager/place_registry_node.py`, `task_manager/setup.py`, `task_manager/package.xml` (`std_srvs`)
- `scripts/setup_pi.sh`: adds `ros-humble-xacro`, `ros-humble-robot-state-publisher`
- `stm32_firmware/Core/Inc/config.h`: `MAX_DUTY` inside `#ifndef`, so `build-fulldutytest/` can use 1.0
- `SETUP.md`: tag table, 40 mm, `st-flash` flashing, links to the new guides

## 3. Dependencies

| Where | Package | Installed? |
|---|---|---|
| Pi | ros-humble-ros-base, rplidar-ros, slam-toolbox, navigation2, camera-calibration, teleop-twist-keyboard | ✅ (setup_pi.sh, 2026-11-27) |
| Pi | ros-humble-xacro, ros-humble-robot-state-publisher | ✅ installed 2026-11-28 |
| Pi | MediaMTX, GStreamer, OpenCV (aruco/AprilTag), python3-smbus, pyserial | ✅ |
| Laptop | ROS 2 Humble, xacro, robot-state-publisher, slam-toolbox, navigation2, rviz2, stlink-tools | ✅ |
| Laptop | .venv (FastAPI, Vosk, NumPy), Vosk model, built frontend | ✅ |

## 4. Missing hardware specifications (fill in)

| Item | Where | Current value |
|---|---|---|
| LiDAR mount: `lidar_x`, `lidar_z`, `lidar_yaw` | launch args / `robot.urdf.xacro` | z 0.135 m (measured 2026-11-29; agrees with deck 0.074 + 0.06). **x 0.06 m not re-measured after the move.** yaw 3.14159: the user confirmed the cable points straight BACK; **still confirm with a box in front and on the left** |
| Camera mount: `cam_x`, `cam_y`, `cam_z`, `cam_pitch` | same | 0.10, 0.0, 0.20 m, 0 rad (guess) |
| IMU mount: `imu_x`, `imu_z`; upside down? (`imu_flip`) | same | 0.0, 0.09 m, false |
| Ultrasonic mount: `us_x`, `us_z` | same | 0.09, 0.05 m |
| Chassis: `track_width`, `wheel_radius`, `wheelbase` | `robot.yaml`, URDF | 0.13, 0.03, 0.115 m (estimate) |
| Drive calibration: `max_wheel_speed`, `min_duty`, `track_scale` | `robot.yaml` | 0.35 m/s, 0.35, 1.6 (SETUP.md §7 procedure) |
| Motor voltage rating | firmware `MAX_DUTY` | 0.60 (about 6 V at 12 V) |
| Battery chemistry | fuse/charging | unknown; fit a 5 A fuse + switch |
| Camera calibration | `~/.ros/camera_info/robot_camera.yaml` | none: distances estimated from a 53.5° field of view |
| Printed tag size | `tag_size` | 0.04 m: measure the print |
| Pi user/hostname | docs use `pi@raspberrypi.local` | hostname kept as `raspberrypi` |

## 5. Remaining manual tasks

1. **Motor power wiring:** battery straight to the L298N 12V terminal (not the buck), ENA/ENB caps **off**, then the motor test (RUNNING F). Both motors are proven working at full power with the caps on.
2. Check each wheel's direction; swap motor wires if one side runs backwards.
3. **Ultrasonic** still gives no reading: check the wiring (Trig CN7-21, Echo CN10-17, 5 V CN7-18, GND CN10-20).
4. Red E-stop press test with firmware 1.5.
5. Pi: done on 2026-11-28 (code synced, clean build of 10 packages, xacro, I2C bus 3 in `config.txt`, places file with the PDF IDs). **Reboot once** after connecting the STM32, LiDAR and IMU, then run `i2cdetect -y 3` (expect 68) and `ls /dev/stm32 /dev/rplidar`.
6. Power: the Pi on the power bank (5 V 3 A), the LiDAR motor on its second port.
7. Print the tag sheet at 100 % and mount the tags 15–25 cm above the floor, about at camera height.
8. Measure and fill in section 4; calibrate the camera; calibrate the drive (SETUP.md §7).
9. Mapping → save → navigation → voice test (RUNNING G–K).

## 6. Known limitations

- **Skid-steer odometry** slips when turning; the IMU gyro corrects yaw, and AMCL/SLAM correct the rest. Without the LiDAR (`nav_lite`), positions drift.
- **The speed sensors can't tell direction**; the STM32 takes the sign from the motor command, so wheels pushed by hand count as "forward".
- **40 mm tags** are only reliable up to about 1.5 m at 640×480. Bigger prints read farther; then change `tag_size` and `max_detection_range_m`.
- **Place positions depend on the map:** recorded in mapping mode, they are valid only with the same saved map.
- **Mock odometry is perfect** and the mock doesn't simulate the IMU, so it tests logic and integration, not localisation robustness.
- **Closing the dashboard while the robot moves triggers an E-stop** (comms-loss rule). That's by design; `goto_place` without a dashboard is not affected.
- **Voice runs on the laptop.** Speech-to-text needs the Vosk model, and stopping by voice is deliberately unsupported.
- **Drag-and-drop STM32 flashing fails** on this board; use `st-flash`.
- The Pi also loads `~/ros2_ws` (a source build of `rplidar_ros` 2.1.4, the same version as the apt package) from `~/.bashrc`. It's compatible with `lidar.launch.py` and was left in place. `~/robot_ws` and `~/krobotics-venv` on the Pi are older folders that this project doesn't use.

## 7. Potential issues to watch for

| Symptom | Likely cause | Fix |
|---|---|---|
| `package 'robot_description' not found` / `xacro: not found` | New apt packages or rebuild missing | Section A + C of RUNNING.md |
| `TF_REPEATED_DATA` or jumping sensor frames | A second static TF publisher (old launch running) | Stop old launches; use `robot.launch.py` |
| RViz: "No transform from laser to map" | Not localised yet / SLAM not started | Wait for `/map`; in navigation set "2D Pose Estimate" |
| AMCL lost after start | Robot not at Home or turned | Start at Home, or set the pose in RViz |
| No places appear while mapping | Tags too far, too oblique, too small; camera uncalibrated | Pass at 0.6–1.2 m facing the tag; check `/apriltag/detections` |
| Place in the wrong spot | `cam_*` mount values or `lidar_yaw` wrong | Measure; redo mapping (or `/places/delete` + re-sight) |
| Old names or tag IDs on the dashboard | Old `~/robot_places.yaml` | Synced at launch automatically; `.bak` keeps the old file |
| Motors don't move under Nav2 | E-stop latched, dashboard reset needed, or the L298N on the buck | Reset; battery straight to the L298N |
| Spurious E-STOP while driving | Motor noise on the E-stop wires (firmware < 1.4) | Check firmware 1.5; twist the button wires |
| `goto_place`: "No /places message" | Robot launch not running, or a different `ROS_DOMAIN_ID` | Start the launch; match the domain IDs |
| Laptop RViz sees no topics | Domain ID or multicast blocked on Wi-Fi | Same `ROS_DOMAIN_ID`; try a hotspot |
| Under-voltage on the Pi | Weak power bank or cable | 5 V 3 A bank, short thick cable; `vcgencmd get_throttled` |

## Update 2026-11-28 (assembled robot)
- ~~LiDAR direction confirmed by a box test~~ **Withdrawn 2026-11-29:** those checks only matched distances in a busy room. In the photos the cable pointed to the robot's RIGHT (yaw −90°), while the maps used 180° and, after the LiDAR was moved, 0°. A wrong `lidar_yaw` is a likely cause of the scattered maps, not yet proven.
- Turning: skid steer gets a power floor while turning (`turn_min_duty: 0.5` in robot.yaml); keyboard turns up to 2.0 rad/s.
- **Speed sensors miss the slots after assembly** (left ~0, right sporadic). TEMPORARY: `use_speed_sensors: false` in robot.yaml, so odometry comes from the motor model + IMU, and SLAM scan matching corrects it. To restore: realign each slotted disc in its U-gap (LED must blink per slot), check D0 wires (CN7-28 / CN10-13), then set `use_speed_sensors: true` and re-test (~40 counts per wheel turn).
- The Pi rebooted once from a power loss (power bank). `~/power.log` records under-voltage every 2 s (`~/power_log.sh`).
