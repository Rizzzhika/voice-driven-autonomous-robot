# Integration guide

How the inspection robot's software fits together: which program runs where, what each one publishes and subscribes to, the coordinate frames, and the mapping and navigation workflows. For the commands to run, see [RUNNING.md](RUNNING.md). For wiring, see [SETUP.md](SETUP.md).

---

## 1. System architecture

```
 LAPTOP (Ubuntu 22.04)                                   RASPBERRY PI 4 (Ubuntu 22.04, ROS 2 Humble)
 ┌──────────────────────────────┐   WebSocket :8765     ┌───────────────────────────────────────────────────┐
 │ Browser dashboard (React)    │◄────────────────────►│ robot_gateway ──/task_manager/command──► task_manager│
 │  ├ live video (WebRTC) ◄─────┼──── :8889 ◄──────────┤ MediaMTX ◄── camera_node ──► apriltag_detector      │
 │  ├ map, places, state        │                       │                                │                   │
 │  └ push-to-talk              │                       │                  /apriltag/detections + TF tag_<id> │
 │ voice_service (FastAPI :8000)│                       │                                ▼                   │
 │  ├ STT (Vosk, grammar = places)                      │                         place_registry ─► /places  │
 │  ├ intent network (NumPy)    │                       │                         (YAML semantic database)   │
 │  └ command parser            │                       │ task_manager ──NavigateToPose──► Nav2 / nav_lite   │
 └──────────────────────────────┘                       │ Nav2 ─► /cmd_vel_unsafe ─► safety_supervisor ─►    │
                                                        │                              /cmd_vel              │
                                                        │ stm32_bridge (real) or robot_mock (simulation)     │
                                                        │ rplidar_ros ─► /scan ─► slam_toolbox / AMCL        │
                                                        │ robot_imu (MPU-6050, I2C bus 3) ─► /imu/data_raw   │
                                                        │ robot_state_publisher (URDF) ─► static TF          │
                                                        └─────────────────────┬─────────────────────────────┘
                                                                              │ USB serial 115200, CRC-8 frames
                                                        ┌─────────────────────▼─────────────────────────────┐
                                                        │ STM32 Nucleo-F303RE (firmware 1.5, 100 Hz loop)    │
                                                        │ L298N PWM/direction · speed sensors · HC-SR04 ·    │
                                                        │ E-stop button (hardware latch) · watchdog          │
                                                        └───────────────────────────────────────────────────┘
```

**Where the "neural network" runs:** on the laptop, in `voice_service/intent_net.py`, trained by `train_intent_net.py`. Place names are replaced by the token `<place>` before the network sees a sentence, so new place names never need retraining. The dashboard sends the parsed command (`{"intent": "NAVIGATE", "destination": "PLC1"}`) to the Pi.

## 2. ROS 2 packages

| Package | Type | Runs on | Purpose |
|---|---|---|---|
| `robot_bringup` | launch + config | Pi | `robot.launch.py` (everything), `nav2.launch.py`, `lidar.launch.py`, `dashboard.launch.py`; all YAML configs |
| `robot_description` | URDF/Xacro | Pi | Robot model; `robot_state_publisher` publishes every fixed sensor frame |
| `stm32_bridge` | Python node | Pi | **Hardware abstraction:** `/cmd_vel` → STM32 motor commands; speed sensors + IMU → `/odom` + TF; ultrasonic; E-stop handshake |
| `robot_mock` | Python node | Pi or laptop | **Mock hardware:** the same interface as `stm32_bridge` + LiDAR + camera tags, simulated in a 6 × 4 m lab |
| `robot_imu` | Python node | Pi | MPU-6050 on I2C bus 3 → `/imu/data_raw` (gyro bias auto-calibrated) |
| `robot_vision` | Python nodes | Pi | `camera_node` (one capture → H.264 to MediaMTX + 10 fps frames), `apriltag_detector` (tag36h11 → pose TF + JSON) |
| `task_manager` | Python nodes | Pi | `place_registry` (semantic landmark database), `task_manager` (task state machine + `NavigateToPose` client), `goto_place` (CLI) |
| `safety_supervisor` | Python node | Pi | Gates every velocity command; software E-stop latch; reset rules; dashboard heartbeat |
| `robot_gateway` | Python node | Pi | WebSocket bridge to the dashboard (state, map, scan, places, detections, commands) |
| `nav_lite` | Python node | Pi | `NavigateToPose` without a LiDAR (straight lines + ultrasonic stop) |
| External | apt | Pi | `rplidar_ros`, `slam_toolbox`, Nav2 (`map_server`, `amcl`, `controller_server`, `planner_server`, `behavior_server`, `bt_navigator`, `velocity_smoother`, `lifecycle_manager`), `robot_state_publisher`, `xacro` |

Laptop-only, not ROS packages: `voice_service/` (STT + intent network + parser + web server), `frontend/` (dashboard), `mock_robot/` (stand-alone WebSocket robot simulator for dashboard work without ROS).

## 3. Topics

| Topic | Type | Publisher(s) | Subscriber(s) |
|---|---|---|---|
| `/cmd_vel_unsafe` | geometry_msgs/Twist | Nav2 `velocity_smoother`, `nav_lite`, teleop | `safety_supervisor` |
| `/cmd_vel` | geometry_msgs/Twist | `safety_supervisor` only | `stm32_bridge` / `robot_mock` |
| `/odom` | nav_msgs/Odometry | `stm32_bridge` / `robot_mock` | Nav2, `safety_supervisor`, `task_manager`, `robot_gateway` |
| `/scan` | sensor_msgs/LaserScan (frame `laser`) | `rplidar_ros` / `robot_mock` (or `stm32_bridge` ultrasonic without LiDAR) | `slam_toolbox`, AMCL, costmaps, `robot_gateway` |
| `/map` | nav_msgs/OccupancyGrid (latched) | `slam_toolbox` / `map_server` / `nav_lite` | Nav2, `robot_gateway` |
| `/plan` | nav_msgs/Path | Nav2 planner / `nav_lite` | `robot_gateway` |
| `/imu/data_raw` | sensor_msgs/Imu (frame `imu_link`) | `robot_imu` | `stm32_bridge` (gyro z for yaw) |
| `/ultrasonic/range` | sensor_msgs/Range (frame `ultrasonic_link`) | `stm32_bridge` / `robot_mock` | `nav_lite` |
| `/camera/image_raw` | sensor_msgs/Image (frame `camera_optical_frame`) | `camera_node` | `apriltag_detector` |
| `/camera/camera_info` | sensor_msgs/CameraInfo | `camera_node` | `apriltag_detector` |
| `/camera/status` | std_msgs/String (JSON) | `camera_node` | `robot_gateway` |
| `/apriltag/detections` | std_msgs/String (JSON) | `apriltag_detector` / `robot_mock` | `place_registry`, `robot_gateway` |
| `/places` | std_msgs/String (JSON, latched) | `place_registry` | `task_manager`, `robot_gateway`, `goto_place` |
| `/places/mark_here` | std_msgs/String (place name) | you (`ros2 topic pub`) | `place_registry` |
| `/places/delete` | std_msgs/String (place name) | you | `place_registry` |
| `/task_manager/command` | std_msgs/String (JSON) | `robot_gateway`, `goto_place` | `task_manager` |
| `/task_manager/command_result` | std_msgs/String (JSON) | `task_manager` | `robot_gateway`, `goto_place` |
| `/task_manager/state` | std_msgs/String (JSON, 10 Hz) | `task_manager` | `robot_gateway`, `goto_place` |
| `/voice/command` | std_msgs/String (JSON) | `robot_gateway` | (log only) |
| `/safety/motor_enable` | std_msgs/Bool (latched) | `safety_supervisor` | `stm32_bridge` / `robot_mock` |
| `/safety/estop_active` | std_msgs/Bool (latched) | `safety_supervisor` | `task_manager` |
| `/safety/state` | std_msgs/String (JSON) | `safety_supervisor` | `robot_gateway` |
| `/safety/heartbeat` | std_msgs/Empty | `robot_gateway` (dashboard alive) | `safety_supervisor` |
| `/safety/physical_estop` | std_msgs/Bool | `stm32_bridge` / `robot_mock` | `safety_supervisor` |
| `/safety/stm32_latched` | std_msgs/Bool | `stm32_bridge` / `robot_mock` | `safety_supervisor` |
| `/safety/controller_ok` | std_msgs/Bool | `stm32_bridge` / `robot_mock` | `safety_supervisor` |
| `/stm32/status` | std_msgs/String (JSON) | `stm32_bridge` | (diagnostics) |
| `/mock/press_estop` | std_msgs/Bool | you (simulation only) | `robot_mock` |
| `/robot_description` | std_msgs/String (latched) | `robot_state_publisher` | RViz |

**Services and actions**

| Name | Type | Server | Clients |
|---|---|---|---|
| `navigate_to_pose` | nav2_msgs/action/NavigateToPose | Nav2 `bt_navigator` / `nav_lite` | `task_manager` |
| `/safety/estop` | std_srvs/Trigger | `safety_supervisor` | `robot_gateway`, `stm32_bridge` |
| `/safety/reset` | std_srvs/Trigger | `safety_supervisor` | `robot_gateway` |
| `/places/save` | std_srvs/Trigger | `place_registry` | you |
| `/places/reload` | std_srvs/Trigger | `place_registry` | you |
| `/camera/set_camera_info` | sensor_msgs/SetCameraInfo | `camera_node` | `camera_calibration` (COMMIT button) |
| `/slam_toolbox/serialize_map` | slam_toolbox/SerializePoseGraph | `slam_toolbox` | `scripts/save_map.sh` |

## 4. TF frame tree

```
map                                   slam_toolbox (mapping) or AMCL (navigation)
└── odom                              stm32_bridge (wheel speed sensors + IMU gyro) or robot_mock
    ├── base_link                     robot centre ON THE FLOOR; x forward, y left, z up
    │   ├── laser                     URDF  (lidar_x, lidar_z, lidar_yaw)
    │   ├── imu_link                  URDF  (imu_x, imu_z)
    │   ├── ultrasonic_link           URDF  (us_x, us_z)
    │   ├── left/right_front/rear_wheel_link   URDF
    │   └── camera_link               URDF  (cam_x, cam_y, cam_z, cam_pitch)
    │       └── camera_optical_frame  URDF  (z forward, x right, y down: REP 103 optical convention)
    │           └── tag_<id>          apriltag_detector (z out of the printed face, towards the camera)
    └── tag_<id>                      robot_mock only (simulated tags are published in odom = world)
```

- All fixed sensor frames come from the URDF (`robot_description`). `robot.launch.py` therefore passes `publish_static_tf:=false` to `lidar.launch.py` and `dashboard.launch.py`, so each frame has exactly one publisher. Launching those files on their own (or `robot.launch.py description:=false`) brings the old `static_transform_publisher`s back.
- REP 105: `map → odom → base_link`. Nav2 (`robot_base_frame: base_link`, `global_frame: map`, local costmap in `odom`), slam_toolbox (`base_frame: base_link`, `odom_frame: odom`) and AMCL use the same names.

## 5. Semantic mapping and landmark validation

`place_registry` turns AprilTag sightings into navigation goals:

1. `apriltag_detector` measures each tag's 6-DoF pose with `solvePnP` (tag size 0.04 m, camera intrinsics from `/camera/camera_info`) and broadcasts `camera_optical_frame → tag_<id>`.
2. For each detection, `place_registry` looks up `map → tag_<id>` and computes the **goal pose**: `standoff_m` (0.6 m) in front of the tag along its face normal, facing the tag.
3. **Validation filters:**
   - ignored beyond `max_detection_range_m` (1.5 m)
   - ignored when seen too obliquely (`facing` < 0.5)
   - ignored when the tag lies flat (no horizontal normal)
   - ignored for IDs not in the `tags:` table
   - a new place is accepted only after `min_sightings` (5) sightings that agree within 0.3 m; otherwise it keeps collecting
4. **Refinement:** in mapping mode (`update_existing:=true`), every further sighting refines the place by a running average, capped at 50 samples.
5. **Persistence:** `~/robot_places.yaml` stores the tag table and the places with `samples` and `updated`. It is written atomically within 1 s of any change, and `/places/save` forces a write. On each launch the tag table is refreshed from `robot_bringup/config/places.yaml`; recorded positions are kept.

The tag table comes from `apriltag_landmarks_printable.pdf`: tag36h11, 40 mm, IDs 0–11 = PLC1, PLC2, PLC3, PID1, PID2, PID3, Cobot, Station1, Station2, Station3, Station4, Home.

## 6. Command flow: voice to wheels

```
"go to P L C one"  (push-to-talk in the dashboard)
  → voice_service: Vosk STT with a grammar of command words + place words  → "go to plc one"
  → command_parser.mask_places: "go to <place>", place = PLC1 (numbers must match exactly)
  → intent network: NAVIGATE (confidence 0.99)        → parser: {"intent":"NAVIGATE","destination":"PLC1"}
  → dashboard → WebSocket → robot_gateway → /task_manager/command (JSON)
  → task_manager: checks the place exists in /places, E-stop clear → NavigateToPose(goal = PLC1 pose in map)
  → Nav2: global plan (NavFn) → Regulated Pure Pursuit → velocity_smoother → /cmd_vel_unsafe
  → safety_supervisor (latch, heartbeat, reset rules) → /cmd_vel
  → stm32_bridge: twist → wheel speeds → motor duty → serial frame → STM32 → L298N
  → STM32 enforces: 60 % power cap, 0.5 s command timeout, ultrasonic 20 cm forward block, E-stop latch
```

`ros2 run task_manager goto_place PLC1` enters this chain at `/task_manager/command`, with no dashboard or voice needed.

Intents: `NAVIGATE <place>`, `INSPECT [<place>]` (go, then wait 10 s with the live feed, then return home automatically), `PATROL` (visit every place), `RETURN` (go Home). Stopping by voice is deliberately not supported; use the E-stop or the Cancel button.

## 7. Mapping workflow

1. Start at Home with tag 11 behind or beside the robot: `robot.launch.py mode:=mapping`.
2. `slam_toolbox` (online async) builds `/map` from `/scan`. Nav2 runs too, so you can already send goals inside the explored area.
3. Drive slowly, using teleop or the dashboard, past every tag at 0.6–1.2 m, facing it. Each tag becomes a place after 5 consistent sightings. The dashboard shows them appearing.
4. Save: `scripts/save_map.sh map` writes `~/maps/map.yaml/.pgm` (for AMCL) and the slam_toolbox pose graph, and `ros2 service call /places/save std_srvs/srv/Trigger` writes the places.

## 8. Navigation workflow

1. `robot.launch.py` (default `mode:=navigation`, `map:=~/maps/map.yaml`) starts `map_server` + AMCL. If the map file is missing it falls back to mapping mode.
2. AMCL's initial pose is (0, 0, 0), i.e. Home. Start the robot at Home, or set the pose with RViz "2D Pose Estimate".
3. Send goals by voice, from the dashboard, with `goto_place`, or with RViz "2D Goal Pose".

## 9. Hardware abstraction

| Interface (the contract) | Real robot (`hardware:=real`) | Simulation (`hardware:=mock`) |
|---|---|---|
| `/cmd_vel` in, `/odom` + `odom→base_link` out | `stm32_bridge` → STM32 firmware 1.5 | `robot_mock` (unicycle model, accel limits, wall collisions) |
| `/scan` | `rplidar_ros` (RPLIDAR A2M12, 256000 baud) | `robot_mock` (360 rays, 1 cm noise) |
| `/ultrasonic/range` | STM32 HC-SR04 | `robot_mock` (±7.5° cone) |
| `/imu/data_raw` | `robot_imu` (MPU-6050) | not simulated (odometry is perfect) |
| AprilTags (`/apriltag/detections` + `tag_<id>` TF) | `camera_node` + `apriltag_detector` | `robot_mock` (53.5° field of view, line of sight, range 1.5 m) |
| Safety handshake (`/safety/*`) | STM32 E-stop pin + latch | `robot_mock` (`/mock/press_estop` simulates the button) |

Everything above this line (safety, Nav2, SLAM, AMCL, places, tasks, gateway, dashboard, voice) is the same code in both modes.

## 10. Camera calibration

Without a calibration file the camera node estimates the lens from a 53.5° field of view. Tag directions are right, but distances (and so place positions) can be several centimetres off. To calibrate (needs `ros-humble-camera-calibration` and a printed checkerboard, e.g. 8×6 inner corners with 25 mm squares):

```bash
ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.025 \
  --ros-args -r image:=/camera/image_raw -r camera:=/camera
```

Move the board around until CALIBRATE lights up, press it, then press COMMIT. `camera_node` saves `~/.ros/camera_info/robot_camera.yaml` and uses it from then on. `robot_bringup/config/camera_info_template.yaml` shows the file format.

## 11. Configuration reference

| File | What to set |
|---|---|
| `robot_bringup/config/robot.yaml` | `stm32_bridge`: `track_width`, `wheel_radius`, `ticks_per_rev` (40), `max_duty` (0.6), `max_wheel_speed`, `min_duty`, `track_scale`, `use_imu`; `nav_lite` |
| `robot_bringup/config/nav2.yaml` | AMCL, costmaps (`robot_radius` 0.12, `inflation_radius` 0.30), RPP speeds, velocity smoother limits |
| `robot_bringup/config/slam.yaml` | slam_toolbox resolution (0.05), range, loop closure |
| `robot_bringup/config/dashboard.yaml` | camera, `tag_size` (0.04), place registry filters, task timings, safety timeouts |
| `robot_bringup/config/places.yaml` | the tag-ID → name table (from the PDF) and the initial Home place |
| `robot_description/urdf/robot.urdf.xacro` | chassis size and **sensor mount positions** (also launch arguments) |
| `stm32_firmware/Core/Inc/config.h` | firmware: `MAX_DUTY`, PWM frequency, speed-sensor slots, E-stop type, obstacle distance |
