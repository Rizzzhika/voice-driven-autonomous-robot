# Running the robot: manual execution guide

Run these steps **in order**. Each command is in its own block. Commands marked **(laptop)** run in `~/stm32/dashboard_robotics` on the laptop; commands marked **(Pi)** run on the Raspberry Pi in `~/dashboard_robotics` (log in with `ssh pi@raspberrypi.local`, or `ssh pi@<Pi IP>` if `.local` names don't resolve on your network).

Nothing here has been run for you. Report any error output and we debug it in the next phase.

---

## A. Dependency installation (once)

**(Pi)** System packages, ROS 2 Humble packages, MediaMTX, serial/I2C/camera permissions. This also installs the new dependencies `ros-humble-xacro` and `ros-humble-robot-state-publisher`:
```bash
cd ~/dashboard_robotics && bash scripts/setup_pi.sh
```
**(Pi)** If ROS was already installed earlier, just add the new packages:
```bash
sudo apt install -y ros-humble-xacro ros-humble-robot-state-publisher ros-humble-camera-calibration
```
**(Pi)** The IMU on pins 7/29 needs I2C bus 3. `setup_pi.sh` adds `dtoverlay=i2c3,pins_4_5` to `/boot/firmware/config.txt`; then reboot once:
```bash
sudo reboot
```
**(laptop)** Python environment, voice model and dashboard:
```bash
python3 -m venv .venv --system-site-packages
```
```bash
.venv/bin/pip install -r requirements.txt
```
```bash
bash scripts/get_voice_model.sh
```
```bash
npm --prefix frontend install && npm --prefix frontend run build
```
**(laptop, only for flashing the STM32 and for the simulation):**
```bash
sudo apt install -y stlink-tools ros-humble-xacro ros-humble-robot-state-publisher ros-humble-slam-toolbox ros-humble-navigation2
```

## B. Copy the project to the Pi (after every change on the laptop)

**(laptop)**
```bash
rsync -av --exclude .venv --exclude .vscode --exclude .pytest_cache --exclude frontend --exclude voice_service --exclude 'robot_ws/build' --exclude 'robot_ws/install' --exclude 'robot_ws/log' --exclude 'stm32_firmware/drivers' --exclude 'stm32_firmware/build*' ./ pi@raspberrypi.local:~/dashboard_robotics/
```

## C. Workspace building

**(Pi)** Build. `--symlink-install` means later Python edits need no rebuild, but new files, packages or entry points do:
```bash
cd ~/dashboard_robotics/robot_ws && source /opt/ros/humble/setup.bash && colcon build --symlink-install
```
**(laptop, for the simulation only)**
```bash
cd ~/stm32/dashboard_robotics/robot_ws && source /opt/ros/humble/setup.bash && colcon build --symlink-install
```
Expected: `Summary: 10 packages finished`. The `byte-compiling is disabled` warnings are harmless.

## D. Environment setup (every new terminal)

```bash
source /opt/ros/humble/setup.bash && source ~/dashboard_robotics/robot_ws/install/setup.bash
```
(On the laptop: `source ~/stm32/dashboard_robotics/robot_ws/install/setup.bash`.) `setup_pi.sh` adds both lines to the Pi's `~/.bashrc`. If the laptop and Pi should see each other's ROS topics, use the same `ROS_DOMAIN_ID` on both (default 0).

## E. STM32 firmware (only when it changed)

**(laptop)** Nucleo USB cable on the laptop:
```bash
st-flash --reset write stm32_firmware/prebuilt/rover_motor_ctrl.bin 0x08000000
```
```bash
.venv/bin/python scripts/stm32_check.py --port /dev/ttyACM0
```
Expect `STM32 firmware 1.5`. Then move the cable back to the Pi.

## F. Hardware checks before the first launch (Pi, wheels off the ground)

**STM32 status:** nothing moves. Press the red button and wave at the ultrasonic during the 20 s:
```bash
python3 ~/dashboard_robotics/scripts/stm32_check.py --watch 20
```
**Motor test:** each side forward and back, 2 s each:
```bash
python3 ~/dashboard_robotics/scripts/stm32_check.py --reset --motors
```
**LiDAR:**
```bash
python3 ~/dashboard_robotics/scripts/lidar_check.py
```
**IMU** (expects `68` in the grid):
```bash
i2cdetect -y 3
```

## G. Mapping mode

Put the robot at **Home** (in front of tag 11), facing into the room.

**(Pi, terminal 1)**
```bash
ros2 launch robot_bringup robot.launch.py mode:=mapping
```
**(laptop)** Dashboard and voice. Open http://localhost:8000; if `raspberrypi.local` doesn't resolve, use `http://localhost:8000/?robot=<Pi IP>`:
```bash
./run_laptop.sh
```
**(Pi, terminal 2)** Drive slowly past every tag, 0.6–1.2 m away and facing it, until each appears as a place on the dashboard:
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_unsafe
```
**(laptop, optional)** Watch the map grow in RViz. This needs `ROS_DOMAIN_ID` matching the Pi's:
```bash
rviz2 -d ~/stm32/dashboard_robotics/robot_ws/src/robot_bringup/config/mapping.rviz
```

## H. Map and database saving (while mapping is still running)

**(Pi)** Map for AMCL plus the slam_toolbox pose graph, saved to `~/maps/map.*`:
```bash
bash ~/dashboard_robotics/scripts/save_map.sh map
```
**(Pi)** Places database (also saved automatically within 1 s of every change):
```bash
ros2 service call /places/save std_srvs/srv/Trigger
```
**(Pi)** Optional: store a place by driving there instead of using its tag:
```bash
ros2 topic pub --once /places/mark_here std_msgs/msg/String "{data: Station1}"
```
**(Pi)** Optional: remove a wrongly placed place (its tag can add it again):
```bash
ros2 topic pub --once /places/delete std_msgs/msg/String "{data: Station1}"
```
Then stop the launch with Ctrl+C.

## I. Navigation mode

Put the robot back at **Home**, facing the same way as when mapping started.

**(Pi, terminal 1)**
```bash
ros2 launch robot_bringup robot.launch.py
```
**(laptop)**
```bash
./run_laptop.sh
```
Send goals in any of these ways:
- **Voice:** hold Push to talk and say "go to P L C one", "inspect station three", "go to the cobot" or "go home".
- **(Pi, terminal 2)** From the command line:
  ```bash
  ros2 run task_manager goto_place --list
  ```
  ```bash
  ros2 run task_manager goto_place PLC1
  ```
  ```bash
  ros2 run task_manager goto_place station3 --inspect
  ```
  ```bash
  ros2 run task_manager goto_place --home
  ```
- **RViz:** "2D Goal Pose". If AMCL is lost, use "2D Pose Estimate" first.

## J. Simulation (no robot needed, laptop or Pi)

Everything above the hardware layer runs against `robot_mock`: a simulated 6 × 4 m lab with the 12 tags on its walls, a LiDAR, the ultrasonic and the E-stop handshake.

```bash
ros2 launch robot_bringup robot.launch.py hardware:=mock mode:=mapping
```
In a second terminal:
```bash
./run_laptop.sh
```
Open `http://localhost:8000/?robot=localhost`. Drive with teleop as in G; places appear as the simulated camera passes the tags. Save with H, then run navigation with `hardware:=mock` and use I. To simulate the red button:
```bash
ros2 topic pub --once /mock/press_estop std_msgs/msg/Bool "{data: true}"
```

## K. Manual testing checklist

| Test | How | Expected |
|---|---|---|
| Video | Dashboard | Live camera at about 30 fps |
| STM32 link | `ros2 topic echo /stm32/status --once` | `connected`, firmware 1.5 |
| Odometry | Push the robot 1 m by hand, `ros2 topic echo /odom --field pose.pose.position` | x ≈ 1.0 |
| LiDAR | `ros2 topic hz /scan` | about 10 Hz |
| IMU | `ros2 topic hz /imu/data_raw` | about 100 Hz after 2 s still |
| TF tree | `ros2 run tf2_tools view_frames` | `map → odom → base_link → laser / imu_link / camera_link → camera_optical_frame` |
| Tags | Hold a tag 0.8 m in front of the camera, `ros2 topic echo /apriltag/detections` | correct `id`, `distance` ≈ 0.8 |
| Places | `ros2 run task_manager goto_place --list` | 12 places after mapping |
| Red E-stop | Press while driving | Motors stop at once; dashboard E-STOP; reset needs release + Reset |
| Ultrasonic | Hand 15 cm in front, drive forward | Forward blocked, reverse works |
| Comms loss | Close the dashboard tab while driving | E-stop within 1 s |
| Navigation | `goto_place PLC1` | Drives there, stops 0.6 m in front of the tag, facing it |
| Voice | "inspect station three" | Goes, waits 10 s, returns Home |

## Execution order summary

1. A (once), then B → C on every change, then D in every terminal.
2. E only when the firmware changed.
3. F before the first launch, or after rewiring.
4. G → H once per room, then I every time after that.
5. J at any time, without hardware.

## L. Shortcuts (Pi)

```bash
bash ~/dashboard_robotics/scripts/robot_start.sh mapping     # start mapping in the background (log ~/robot_launch.log)
```
```bash
bash ~/dashboard_robotics/scripts/robot_start.sh             # start navigation (autonomous) on ~/maps/map.yaml
```
```bash
bash ~/dashboard_robotics/scripts/robot_stop.sh              # stop everything
```
```bash
source ~/dashboard_robotics/robot_ws/install/setup.bash && python3 ~/dashboard_robotics/scripts/robot_health.py   # health check
```
In mapping mode, drive with the dashboard's **arrow keys** (Enter = brake) and press **Save map & places** when done.
