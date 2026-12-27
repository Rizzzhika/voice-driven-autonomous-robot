# Setup, Wiring and Running Guide

The full hardware and software setup for the voice-driven inspection robot. For the project overview and its current status, see the main [README](README.md).

The design goal: say what to do ("go to PLC 1 and start inspection"), and the robot drives there, avoids what's in front of it, and streams live video to the dashboard on your laptop. Autonomous navigation is not yet working reliably, because the LiDAR map is not yet clean (see [README](README.md#current-status)).

```
LAPTOP                                        RASPBERRY PI 4 (ROS 2 Humble)                      STM32 NUCLEO-F303RE
Browser dashboard ◄─ WebRTC video ─────────── MediaMTX ◄─ camera_node ◄─ Pi camera
   │   ▲          ◄─ WebSocket state ──────── robot_gateway ◄─ task_manager ─► nav_lite ─┐
   │   └─ commands, E-STOP ─────────────────►                 safety_supervisor ◄────────┘ /cmd_vel_unsafe
   ▼ voice (WAV)                                              │ /cmd_vel (gated)
voice_service (speech → your NumPy net → parser)             stm32_bridge ◄── USB ──►   firmware ─► L298N ─► 4 motors
                                                              ▲ /odom, ultrasonic, E-stop   ▲ HC-SR04 ultrasonic
                                                                                            ▲ blue button = E-STOP
```

| Folder | What it is | Runs on |
|---|---|---|
| `frontend/` | Dashboard (React + TypeScript + Vite) | laptop browser |
| `voice_service/` | Serves the dashboard + voice: speech-to-text → **your NumPy intent net** → parser | laptop |
| `stm32_firmware/` | Motor controller firmware: PWM to the L298N, ultrasonic, E-stop, watchdog | STM32 |
| `robot_ws/src/stm32_bridge` | USB link to the STM32: `/cmd_vel` → motors, `/odom`, ultrasonic, E-stop handshake | Pi |
| `robot_ws/src/nav_lite` | Fallback "go to place" when the LiDAR is off (turn, drive, turn, stop at obstacles). With the LiDAR, Nav2 is used instead | Pi |
| `robot_ws/src/task_manager` | Task state machine + AprilTag place registry | Pi |
| `robot_ws/src/safety_supervisor` | Latched E-stop, velocity gate, watchdog | Pi |
| `robot_ws/src/robot_gateway` | WebSocket/HTTP bridge between the dashboard and ROS 2 | Pi |
| `robot_ws/src/robot_vision` | Camera → H.264 video + AprilTag detection | Pi |
| `robot_ws/src/robot_bringup` | **`robot.launch.py`** (starts everything) + config files | Pi |
| `scripts/setup_pi.sh` | One-time Raspberry Pi setup | Pi |
| `mock_robot/` | Fake robot for working on the dashboard without hardware | laptop |
| `docs/protocol.md` | Every message between the dashboard and the robot | — |

---

> **For the viva:** [VIVA_GUIDE.md](VIVA_GUIDE.md) explains the whole project: architecture, every module, the algorithms, problems solved, tests and likely questions.
>
> **More documentation:** [RUNNING.md](RUNNING.md) gives the exact commands in order (install, build, mapping, navigation, saving, testing). [INTEGRATION_GUIDE.md](INTEGRATION_GUIDE.md) covers the architecture, topics, TF tree and workflows. [PROJECT_STATUS.md](PROJECT_STATUS.md) lists what is done, what is still unmeasured and what to watch for. To try everything without the robot, use `hardware:=mock`.

## 0. Know the current limits

With the **RPLIDAR A2** the robot builds a real map of the room and finds its own position on it (Nav2 + AMCL). It plans around obstacles it can see. The wheel speed sensors give real distance, but the motors still run open-loop, so speeds are approximate.

| Works | Limits |
|---|---|
| Map the room by driving around once (`mode:=mapping`), save it, then navigate on it | Start the robot at the same spot and heading where mapping started (or set its pose in RViz) |
| Voice and dashboard commands send it to places; Nav2 plans around obstacles | The LiDAR sees only at its own height: low objects under the scan plane are caught only by the ultrasonic |
| Live video, AprilTag labels on the video | Top speed about 0.2 m/s while navigating |
| E-stop (dashboard, red button, blue button), watchdogs | |
| Ultrasonic: the STM32 itself blocks forward driving at 20 cm | |

Without the LiDAR (`lidar:=false`) it falls back to `nav_lite`: straight-line trips of 1–2 m with ultrasonic stop.

---

## 1. Hardware

| Part | Notes |
|---|---|
| Raspberry Pi 4 + case with fan | Fan on **pin 4 (5V) and pin 6 (GND)**, always on |
| microSD ≥ 32 GB | Ubuntu Server 22.04 LTS 64-bit |
| STM32 NUCLEO-F303RE | Connected to the Pi by its USB cable |
| L298N motor driver | Drives 4 DC motors: 2 per side, wired in parallel |
| 4 DC gear motors + wheels | Wheel radius 3 cm, track 13 cm, wheelbase 11.5 cm |
| HC-SR04 ultrasonic sensor | Front of the chassis, facing forward |
| RPLIDAR A2 + its USB adapter | 360° laser scanner on top of the robot, USB to the Pi. See [2.8](#28-rplidar-a2-lidar) |
| HW-688 step-down converter | Battery → fixed 5 V on its USB-A port → Pi 4 through a USB-A → USB-C cable (needs ≥ 3 A) |
| Battery | 12 V, 4000 mAh. Add an inline 3–5 A fuse and a switch on the + wire |

> **Motor power is capped at 60 %** (`MAX_DUTY 0.60` in `config.h`, `max_duty: 0.6` in `robot.yaml`). The L298N turns 12 V into about 10 V, so 60 % gives about 6 V, the most that 3–6 V gear motors can take. Only raise both settings if your motors are rated 9–12 V.
| Pi Camera v1 (OV5647) | CSI ribbon, or a USB webcam |

## 2. Wiring

> **Do all wiring with the battery disconnected.** Join every GND together: the battery −, the L298N GND, the buck converter IN− and OUT−, and the Nucleo GND. Without a shared ground the motors won't respond.

### 2.1 Power

```
Battery + ──[fuse 3–5 A]──[switch]──┬──► L298N "12V" terminal       (motor power)
                                     └──► HW-688 input +  (screw terminal OR DC jack, not both)
Battery − ───────────────────────────┬──► L298N GND ──► Nucleo GND (CN7 pin 20)
                                     └──► HW-688 input −
HW-688 USB-A (5 V) ──► USB-A → USB-C cable ──► Pi 4
Pi USB-A port ──► Nucleo mini-USB (ST-LINK side)   powers the Nucleo + carries the data
```

- The HW-688 gives a fixed 5 V on its USB-A port; nothing to adjust. The Pi 4 needs 3 A from it.
- Power the Pi through **USB-C**, not the GPIO 5 V pins. Pins 2 and 4 are 5 V outputs, and the fan uses pin 4.
- **L298N "5V-EN" jumper:** leave it ON (fine for a 12 V battery). Don't connect the L298N "5V" terminal to anything.
- **Never** connect a converter output to the Nucleo's 3V3 or 5V header pins. The Nucleo is powered only through its USB.
- No extra resistors or capacitors are needed. Optional: a 0.1 µF ("104") ceramic capacitor across each motor's terminals to cut motor noise.

### 2.2 Raspberry Pi 4 pins

The Pi needs **no GPIO wiring at all**. Everything goes over USB or the camera connector.

| Pi pin | Connected to | Notes |
|---|---|---|
| **Pin 4** (5 V) | Fan **+** (red) | Already fitted by the case. Fan runs all the time |
| **Pin 6** (GND) | Fan **−** (black) | Already fitted |
| USB-A (any) | Nucleo USB cable | Appears as `/dev/stm32` after setup |
| CSI camera connector | Pi camera ribbon | Contacts face the HDMI ports |
| USB-C | HW-688 USB-A output | |
| Pins 1, 7, 29, 9 | GY-521 (MPU-6050) IMU | 1 = VCC (3.3 V), 7 = SDA, 29 = SCL, 9 = GND. I2C bus 3 (`dtoverlay=i2c3`, set by `setup_pi.sh`). Check: `i2cdetect -y 3` shows 68 |

```
            Pi 4 GPIO header (USB ports at the bottom)
   IMU VCC ──► 3V3  (1) (2)  5V
                    (3) (4)  5V   ◄── fan +
                    (5) (6)  GND  ◄── fan −
   IMU SDA ──► GPIO4 (7) (8)
   IMU GND ──►  GND (9) (10)
                     …    …
   IMU SCL ──► GPIO5 (29) (30)
                     …    …       (nothing else used)
```

### How to find Nucleo pins

All STM32 wires go on the two long double-row **morpho** headers. Hold the board with the USB connector at the top:
- **CN7** is the left header and **CN10** the right one.
- **Pin 1** of each is at the top (nearest the USB). The pins go in pairs: odd numbers (1, 3, 5…) in one column, even numbers (2, 4, 6…) in the other.
- Check against ST's NUCLEO-F303RE pinout (user manual UM1724) if in doubt.

### 2.3 STM32 Nucleo ↔ L298N (motors)

Each side's two motors are wired **in parallel**: left front + left rear to OUT1/OUT2, right front + right rear to OUT3/OUT4.

| L298N pin | Nucleo pin | Signal | What it does |
|---|---|---|---|
| **ENA** | **CN10 pin 23** | PA8 | Left side speed (PWM 1 kHz). **Pull the ENA jumper off first** |
| **IN1** | **CN7 pin 34** | PB0 | Left direction |
| **IN2** | **CN10 pin 24** | PB1 | Left direction |
| **IN3** | **CN7 pin 38** | PC0 | Right direction |
| **IN4** | **CN7 pin 36** | PC1 | Right direction |
| **ENB** | **CN10 pin 21** | PA9 | Right side speed (PWM). **Pull the ENB jumper off first** |
| **GND** | **CN7 pin 20** | GND | Must be shared |
| OUT1 / OUT2 | — | — | Left motors (both in parallel) |
| OUT3 / OUT4 | — | — | Right motors (both in parallel) |

If a side drives backwards when you command forward, either swap that side's two motor wires on OUT1/OUT2 (or OUT3/OUT4), or flip `MOTOR_LEFT_INVERT` / `MOTOR_RIGHT_INVERT` in `stm32_firmware/Core/Inc/config.h` and re-flash.

### 2.4 STM32 Nucleo ↔ wheel speed sensors

Two slotted optical sensors (MH-Sensor-Series boards, pins VCC / GND / D0 / A0). The slotted disc on the motor shaft must spin through the U-shaped slot without touching it.

| Sensor pin | Left sensor | Right sensor |
|---|---|---|
| VCC | **CN7 pin 16** (3.3 V) | **CN6 pin 4** (3.3 V), or share CN7 pin 16 |
| GND | **CN7 pin 19** | **CN7 pin 22** |
| D0 | **CN7 pin 28** (PA0) | **CN10 pin 13** (PA6) |
| A0 | not used | not used |

- **Power them from 3.3 V, not 5 V.** PA0 and PA6 are not 5 V-tolerant.
- The STM32 counts every slot edge: 20 slots × 2 = **40 counts per wheel turn** (`SPEED_SENSOR_SLOTS` in `config.h`).
- The sensors can't tell direction; the STM32 uses the direction of the motor power. The motors still run open-loop. The counts give the Pi real distance for odometry.
- The sensor's own LED should blink as a slot passes. Test them with the wheels off the ground: `python3 stm32_firmware/tools/link_test.py --time 20` and turn each wheel by hand. The `ticks L` / `ticks R` numbers should go up.

### 2.5 STM32 Nucleo ↔ HC-SR04 ultrasonic

| HC-SR04 | Nucleo pin | Signal |
|---|---|---|
| VCC | **CN7 pin 18** | 5 V |
| Trig | **CN7 pin 21** | PB7 |
| Echo | **CN10 pin 17** | PB6 |
| GND | **CN10 pin 20** | GND |

The Echo pin outputs 5 V. PB6 is a 5 V-tolerant pin on the STM32F303, so no divider is needed. **Don't move Echo to another pin** without checking that the new pin is 5 V-tolerant ("FT" in the datasheet).
Mount the sensor facing forward about 9 cm in front of the robot's centre. If you put it elsewhere, pass `us_x:=` and `us_z:=` at launch.

### 2.6 E-stop button and status LED

| What | Where |
|---|---|
| **E-stop button** (red, 2 wires, momentary) | One wire on **CN7 pin 1** (PC10), the other on **CN7 pin 8** (GND). Either way round |
| | **Press it = STOP.** The stop stays latched after you let go. Use female jumper wires so the contact is solid. A cut wire is *not* detected, so test the button before each run |
| Blue button (B1) | Also an E-stop: press it and the motors cut instantly |
| Green LED LD2 | **solid** = driving · **slow blink** = waiting for the Pi · **double blink** = obstacle < 20 cm · **fast blink** = E-stop latched |

After any E-stop, the motors stay off until the button is released **and** you press Reset on the dashboard (or run `link_test.py --reset`). Releasing the button alone does not restart the motors.

The firmware ignores the button only if built with `cmake -B build-bench -DBENCH_NO_ESTOP=ON` (bench testing only).

### 2.7 Full Nucleo pin map

| Signal | Header pin | Use | Signal | Header pin | Use |
|---|---|---|---|---|---|
| PA8 | CN10-23 | L298N ENA (PWM) | PB6 | CN10-17 | HC-SR04 Echo |
| PA9 | CN10-21 | L298N ENB (PWM) | PB7 | CN7-21 | HC-SR04 Trig |
| PB0 | CN7-34 | L298N IN1 | PA0 | CN7-28 | Left speed sensor D0 |
| PB1 | CN10-24 | L298N IN2 | PA6 | CN10-13 | Right speed sensor D0 |
| PC0 | CN7-38 | L298N IN3 | PC10 | CN7-1 | E-stop button (to GND) |
| PC1 | CN7-36 | L298N IN4 | PC13 | — | Blue button = E-stop |
| 3V3 | CN7-16, CN6-4 | Speed sensors VCC | PA5 | — | Green LED |
| 5V | CN7-18 | HC-SR04 VCC | PA2/PA3 | — | USB link to the Pi (internal, no wire) |
| GND | CN7-8, 19, 20, 22, CN10-20 | Grounds | PA1, PA7, PB2 | — | *free* |

### 2.8 RPLIDAR A2 (LiDAR)

The LiDAR plugs into the **Raspberry Pi**, not the STM32.

```
RPLIDAR A2 ──(its flat cable)──► USB adapter ──(micro-USB cable)──► Pi USB-A port
                                 adapter "5V" jack ◄──(USB → DC barrel cable)── second Pi USB port  (only if needed)
```

| Part | Connect |
|---|---|
| LiDAR cable | Into the small adapter board (it only fits one way) |
| Adapter **micro-USB** | Pi USB port, with the short micro-USB cable. Data and power |
| Adapter **baud switch** | **256000**. This robot's LiDAR is an **A2M12** (tested: model 0x2C, firmware 1.32). An older A2M8 would need 115200 and `lidar_baud:=115200` |
| Adapter **5V** jack (USB → DC cable) | Only if the motor spins unevenly or the health check fails: extra 5 V for the motor from a second Pi USB port |
| Adapter PWM / GND / TX / RX / 5V pins | Nothing (those are for a UART connection instead of USB) |

**Mounting:**
- On the **top plate, in the centre**, higher than everything else on the robot. Nothing may block its 360° view (camera, wires, standoffs).
- **Cable pointing to the back** of the robot. After the first run, check the direction with the "box in front" test in [6.1](#61-map-the-room-lidar).
- Measure the height of the spinning head's middle above the floor and pass it as `lidar_z:=` (default 0.15 m). If it is not over the robot's centre, pass `lidar_x:=` (metres forward).

**Test it before ROS** (on the laptop or the Pi; the motor spins for 5 s):

```bash
sg dialout -c "python3 scripts/lidar_check.py"
```

It prints the model, firmware, health and the baud rate to use, then `RESULT: OK, the LiDAR works`.

---

## 3. Flash the STM32 (laptop, once)

**Reliable way (use this):** plug the Nucleo into the **laptop** and write the firmware with `st-flash` (from `sudo apt install stlink-tools`):

```bash
st-flash --reset write stm32_firmware/prebuilt/rover_motor_ctrl.bin 0x08000000
```

It ends with "Flash written and verified!". The warning "NRST is not connected" is harmless. The green LED then blinks slowly while it waits for the Pi. Check the version afterwards: `python3 scripts/stm32_check.py --port /dev/ttyACM0` prints `STM32 firmware 1.5`.

**Drag and drop** (copying the `.bin` onto the `NOD_F303RE` USB drive) used to work but on this board now fails with `FAIL.TXT`: "failed to reset/halt the target MCU". The old firmware keeps running, so always check the version.

**After changing `config.h`**, you must rebuild. That needs `sudo apt install gcc-arm-none-eabi libnewlib-arm-none-eabi stlink-tools`.

```bash
cd stm32_firmware && cmake -S . -B build && cmake --build build
```
```bash
st-flash --reset write stm32_firmware/build/rover_motor_ctrl.bin 0x08000000
```

**Quick check, wheels OFF the ground** (needs `pip install pyserial` or `sudo apt install python3-serial`):

```bash
python3 stm32_firmware/tools/link_test.py --reset --pwm 0.5 0.5 --time 2
```

Make sure the red E-stop button isn't pressed. Both sides should spin forward for 2 s. The output shows the motor power (capped at 60 %), the speed-sensor ticks, and the ultrasonic distance in cm.

---

## 4. Set up the Raspberry Pi (once)

1. Flash **Ubuntu Server 22.04 LTS (64-bit)** with Raspberry Pi Imager. In its settings, keep the hostname `raspberrypi`, set the user to `pi`, enter your Wi-Fi, and enable SSH.
2. Boot the Pi, then copy the project from the laptop. The second command skips the big laptop-only folders:

   ```bash
   cd ~/stm32/dashboard_robotics
   ```
   ```bash
   rsync -av --exclude .venv --exclude .vscode --exclude .pytest_cache --exclude frontend --exclude voice_service --exclude 'robot_ws/build' --exclude 'robot_ws/install' --exclude 'robot_ws/log' --exclude 'stm32_firmware/drivers' --exclude 'stm32_firmware/build' ./ pi@raspberrypi.local:~/dashboard_robotics/
   ```
3. On the Pi (`ssh pi@raspberrypi.local`), run the setup script. It takes 10–20 minutes:

   ```bash
   cd ~/dashboard_robotics && bash scripts/setup_pi.sh
   ```

   It installs ROS 2 Humble, the robot's packages and MediaMTX. It gives you access to the serial port and camera, and makes the STM32 always appear as `/dev/stm32`. It also offers to enable the Pi camera and to **start the robot automatically at boot**.
4. Reboot once:

   ```bash
   sudo reboot
   ```

## 5. Set up the laptop (once)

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

---

## 6. Run it

**Put the robot at "Home" before starting**, facing forward. With the LiDAR, Home is the spot where you started mapping: AMCL assumes the robot starts there. (Without the LiDAR, Home is simply wherever the robot is at launch.)

**On the Pi.** Skip this if you enabled auto-start; it is already running:

```bash
ros2 launch robot_bringup robot.launch.py
```

| Option | When |
|---|---|
| `camera:=test` | No camera yet: a moving test pattern |
| `camera:=usb` | USB webcam instead of the Pi camera |
| `encoder:=x264enc` | Hardware video encoder missing |
| `mode:=mapping` | Build the LiDAR map ([6.1](#61-map-the-room-lidar)); AprilTags seen on the way are saved as places |
| `map:=~/maps/kitchen.yaml` | Navigate on a different saved map (default `~/maps/map.yaml`) |
| `lidar_baud:=115200` | An older RPLIDAR A2M8 (adapter switch on 115200) |
| `lidar_yaw:=...` | Where the LiDAR's **cable** points on the robot: back `3.14159` (default), front `0`, left `1.5708`, right `-1.5708` |
| `lidar:=false` | No LiDAR: `nav_lite` straight-line trips + ultrasonic |
| `nav:=none` | No navigation: drive by keyboard (below) |

You should see `connected to STM32 on /dev/stm32`, `STM32 firmware 1.3`, the RPLIDAR's model and health, and `Managed nodes are active` from Nav2.
Without a saved map it says `No saved map ... starting in MAPPING mode instead`.

**On the laptop:**

```bash
./run_laptop.sh
```

Open **http://localhost:8000**, click ⚙, and set the robot address to `raspberrypi.local` (or the Pi's IP address). Then hold **Push to talk** (or Space) and say "go home", "go to PLC one", "inspect station three" or "go to the cobot".

**Drive by keyboard (mapping mode only).** The dashboard shows a **Drive (mapping)** panel. Click anywhere on the page first, then:

| Key | Action |
|---|---|
| ↑ / ↓ | drive forward / backward while held |
| ← / → | turn left / right on the spot (with ↑ or ↓: a curve) |
| **Enter** | **brake**: stop at once and stay stopped until the next arrow press |
| + / − | speed 25 / 50 / 75 / 100 % (100 % = 0.20 m/s) |

Releasing all keys, switching tabs or losing the connection stops the robot within 0.5 s. A guard blocks driving **into** an obstacle, while turning is always allowed: the LiDAR blocks within 25 cm ahead or behind, the ultrasonic (mounted lower, sees low objects) within 20 cm ahead, and the STM32 has its own 20 cm forward block. In navigation mode the arrow keys do nothing: the robot drives itself (voice, `goto_place`, RViz goals).

**First power-on checklist (wheels off the ground):**
1. The LED goes solid while you drive with the keyboard, and blinks slowly when you stop.
2. Pressing `i` spins both sides forward; `j` spins left backward and right forward.
3. Pressing the **blue button** cuts the motors. The dashboard shows E-STOP, source "physical". Then **Reset & Clear** (hold 2 s) works.
4. Put your hand 15 cm in front of the ultrasonic sensor and press `i`. The wheels must NOT turn forward, but `,` (reverse) still works.
5. Close the dashboard tab while driving. The robot latches an E-stop within 1 s.

Useful live views on the Pi:

| Command | Shows |
|---|---|
| `ros2 topic echo /stm32/status` | Connection, flags, motor power, distance, position |
| `ros2 topic echo /ultrasonic/range --field range` | Distance in metres |
| `ros2 topic echo /odom --field pose.pose.position` | Where the robot thinks it is |
| `journalctl -u robot -f` | Logs when running as a service |

---

### 6.1 Map the room (LiDAR)

Do this once per room. Re-do it if the furniture moves a lot.

1. **Put the robot at Home**, facing forward. This spot becomes the map's origin, and later every run must start here.
2. Start mapping on the Pi:
   ```bash
   ros2 launch robot_bringup robot.launch.py mode:=mapping
   ```
3. **Drive slowly around the room** with the **arrow keys on the dashboard** (Enter = brake, see above):
   - Go along the walls, then through the middle. Turn slowly, since fast turns blur the map.
   - **Come back to where you started at the end.** That lets slam_toolbox close the loop and straighten the map.
4. **Watch the map grow** on the dashboard, or in RViz on the laptop (same Wi-Fi, same `ROS_DOMAIN_ID`) with the ready-made view:
   ```bash
   rviz2 -d $(ros2 pkg prefix robot_bringup)/share/robot_bringup/config/mapping.rviz
   ```
   Red dots are the live LiDAR scan, grey/black is the map. Use **2D Goal Pose** to send the robot somewhere.
5. **Save it** with **Save map & places** on the dashboard's Drive panel (or in a Pi terminal: `~/dashboard_robotics/scripts/save_map.sh map`), while mapping is still running. This writes `~/maps/map.yaml` + `map.pgm`. The old map is kept as `.bak`.
6. Stop the launch (`Ctrl+C`), put the robot back at Home, and start normally. It now navigates on the saved map:
   ```bash
   ros2 launch robot_bringup robot.launch.py
   ```

**LiDAR direction:** `lidar_yaw` is the direction its **cable** points (the A2's ROS X axis is on the cable side: `rplidar_A2.png` in `rplidar_ros`). Confirm it with `scripts/sensor_check.py lidar`, with nothing else nearby: a box 40 cm in **front** must lower AHEAD, then a box on the **left** must lower LEFT. Do both: one match can be a coincidence, and front alone cannot show a mirrored scan. Repeat whenever the LiDAR is moved.

**If the robot gets lost** (the scan doesn't line up with the map walls): in RViz click **2D Pose Estimate** and drag an arrow where the robot really is.

## 7. Calibrate the drive (once, on the floor)

All of these settings live in `robot_ws/src/robot_bringup/config/robot.yaml` under `stm32_bridge`. Edit it on the Pi, then restart the launch (or `sudo systemctl restart robot`).

**a) `min_duty`: the lowest power that moves the robot.** Stop the robot software first (`Ctrl+C`, or `sudo systemctl stop robot`), then try increasing values until the robot just starts to roll:

```bash
python3 ~/dashboard_robotics/stm32_firmware/tools/link_test.py --pwm 0.30 0.30 --time 1.5
```

Write that number into `min_duty`. 0.30–0.45 is typical with an L298N.

**b) `max_wheel_speed`: how fast it really drives.** Start the robot software, put the robot on the floor with 1 m of space, and drive at 0.2 m/s for 3 s. It should go 0.6 m:

```bash
timeout 3 ros2 topic pub -r 20 /cmd_vel_unsafe geometry_msgs/msg/Twist "{linear: {x: 0.2}}"
```

Measure the real distance `d` in metres:
- **new `max_wheel_speed` = old × d / 0.6**
- Repeat until it's within about 5 cm.

**c) `track_scale`: how much it really turns.** Turn at 1 rad/s for 3 s. It should turn 172°:

```bash
timeout 3 ros2 topic pub -r 20 /cmd_vel_unsafe geometry_msgs/msg/Twist "{angular: {z: 1.0}}"
```

Measure the real angle `A` in degrees (put tape on the floor along the robot's side):
- **new `track_scale` = old × 172 / A**
- Repeat until it's within about 10°.

After calibration, `/odom` and "go to" become as accurate as open-loop driving can be. Expect roughly 10 cm of error per metre, and more after turns.

---

## 8. Places (AprilTags) and demo flow

- Print tag36h11 AprilTags (for example from https://github.com/AprilRobotics/apriltag-imgs). Measure the black square and set `tag_size` in `robot_bringup/config/dashboard.yaml` (default 0.04 m for the 40 mm sheet), or pass `tag_size:=0.04` at launch. 40 mm tags are read reliably up to about 1.5 m.
- Map tag IDs to names in `robot_bringup/config/places.yaml` (`tags:`). It's copied to `~/robot_places.yaml` on the first launch, and that copy is the live file.
- This robot's places, by tag ID, exactly as printed in `apriltag_landmarks_printable.pdf` (family **tag36h11**, black square **40 mm**; print at 100 %, "Fit to page" off):

  | Tag | Place | Tag | Place | Tag | Place |
  |---|---|---|---|---|---|
  | 0 | PLC1 | 4 | PID2 | 8 | Station2 |
  | 1 | PLC2 | 5 | PID3 | 9 | Station3 |
  | 2 | PLC3 | 6 | Cobot | 10 | Station4 |
  | 3 | PID1 | 7 | Station1 | 11 | Home |

  Say them as words: "go to P L C one", "inspect P I D two", "go to station four", "go to the cobot". You can also type "plc1" or "PLC 1"; both work. A number that isn't a place ("PLC four") is rejected, never swapped for a nearby one. The speech model has no word "cobot", so it hears "co bot" or "cobalt", and both are accepted. Renaming a place never needs retraining: the network only sees `<place>`.
  The live file `~/robot_places.yaml` keeps your recorded positions; on every launch its tag table is refreshed from `config/places.yaml`.
- **Record places:** start with `mode:=mapping` at Home, then drive past each tag with the keyboard. After 5 good sightings the place is saved 0.6 m in front of the tag. Without a LiDAR, place positions are as accurate as the estimated position. Record them in **one** session that starts at Home, and keep trips short.
- **Demo:** start at Home → "Go to PLC 1 and start inspection" → watch the live feed → it waits 10 s → it returns home automatically (or say "return to base").
- You can also type positions into `~/robot_places.yaml` by hand (metres from Home: x forward, y left).

The dashboard map is a blank grid until the LiDAR arrives. It shows the robot, the planned straight line, places, and the ultrasonic obstacle as a dot.

---

## 9. Adding hardware later

| Add | Do this |
|---|---|
| **Mushroom E-stop button** | Safer than the red push button because a cut wire also stops the robot. Wire its **normally-closed** contact between PC10 (CN7 pin 1) and GND, set `ESTOP_EXTERNAL_NC 1` in `config.h`, rebuild and flash |
| **Wheel encoders** | Encoder motors to PA0/PA1 (left) and PA6/PA7 (right). Set `USE_ENCODERS 1` and `ENCODER_CPR` in `config.h`, re-flash, and set `use_encoders: true` in `robot.yaml`. Odometry then becomes real |
| **IMU: GY-521 (MPU-6050), I2C address 0x68** | VCC → Pi pin 1 (3.3 V), SDA → pin 7, SCL → pin 29, GND → pin 9 (I2C bus 3). Leave XDA, XCL, AD0 and INT unconnected. Run its ROS driver and fuse it with `robot_localization` (EKF) to output `/odom`. Then set `publish_tf: false` in `stm32_bridge` |

---

## 10. Troubleshooting

| Symptom | Fix |
|---|---|
| `waiting for the STM32 on USB…` | Check the USB cable (use a data cable, not charge-only). `ls /dev/stm32 /dev/ttyACM*` |
| `cannot open … Permission denied` | `sudo usermod -aG dialout $USER`, then log out and back in (setup does this; reboot once) |
| Dashboard: E-stop reset blocked "Robot is still moving" | `/odom` missing or the STM32 is disconnected. Check `ros2 topic hz /odom` (should be ~50 Hz) |
| Dashboard: reset fails "STM32 did not confirm" | The blue/red button is still held or engaged, or the USB was unplugged. Release it, then reset again |
| Wheels don't turn, LED solid | Battery off, ENA/ENB jumpers still on the L298N, no common GND, or `min_duty` too low |
| One side runs backwards | Swap that side's motor wires, or set `MOTOR_*_INVERT` in `config.h` |
| Robot won't drive forward, LED double-blinks | The ultrasonic sees something closer than 20 cm, or the sensor is tilted at the floor |
| Range always "--" / no `/ultrasonic/range` | Check HC-SR04 wiring (Trig PB7, Echo PB6, 5 V, GND) |
| Pi reboots when the motors start | The buck converter can't supply 3 A, or it's set below 5.0 V |
| Robot stops after 0.3 s with keyboard teleop | teleop only sends on a key press. Hold the key, or press `k`/`i` repeatedly |
| "Go to" ends in the wrong place | Expected without a LiDAR/encoders. Calibrate (section 7) and keep trips short |
| No video | `camera:=test` first. Check `vcgencmd get_camera`, and use `encoder:=x264enc` if there's no hardware encoder |

---

## Reference

### ROS 2 topics added by `stm32_bridge` / `nav_lite`

| Topic | Type | Direction |
|---|---|---|
| `/cmd_vel` | Twist | safety_supervisor → bridge (only gated commands) |
| `/cmd_vel_unsafe` | Twist | nav_lite / Nav2 / teleop → safety_supervisor |
| `/odom` + TF `odom→base_link` | Odometry | bridge (estimated from motor power) |
| `/ultrasonic/range` | Range | bridge |
| `/scan` | LaserScan | bridge (ultrasonic as a 15° scan, for the dashboard) |
| `/safety/physical_estop` | Bool | bridge (blue/red button pressed) |
| `/safety/stm32_latched` | Bool | bridge (reset handshake) |
| `/safety/controller_ok` | Bool | bridge (STM32 answering) |
| `/safety/motor_enable` | Bool | safety_supervisor → bridge |
| `/stm32/status` | String (JSON) | bridge diagnostics |
| `navigate_to_pose` | Action | task_manager → nav_lite (Nav2 later) |
| `/plan`, `/map`, TF `map→odom` | | nav_lite |

### Safety layers, fastest first
1. **STM32:** the blue/red button cuts the motors in hardware-interrupt time and latches.
2. **STM32:** forward driving is refused when the ultrasonic reads < 20 cm.
3. **STM32:** motors stop if the Pi sends nothing for 300 ms. A watchdog resets a hung chip, and any CPU fault kills the PWM.
4. **Pi `stm32_bridge`:** sends zero if `/cmd_vel` stops for 0.5 s, and latches the STM32 when the supervisor says so.
5. **Pi `safety_supervisor`:** the only source of `/cmd_vel`. The latch is cleared only after a reset, with the robot stationary and the STM32 confirming.
6. **Dashboard watchdog:** if the dashboard goes silent for 1 s while the robot moves, the robot latches an E-stop.

### STM32 serial protocol

Frames are `AA 55 <type> <len> <payload> <crc8>` at 115200 baud over the Nucleo's USB. They are defined in `stm32_firmware/Core/Src/link.c` and `robot_ws/src/stm32_bridge/stm32_bridge/protocol.py`, and the two must stay in step.

### Voice pipeline (laptop)

```
hold PTT ─► 16 kHz audio chunks ─WebSocket─► voice_service: Vosk recognises while you talk
release  ─► NumPy intent net (<1 ms) ─► parser ─► {"intent": "INSPECT", "destination": "PLC1"} ─► robot
```

| Stage | File |
|---|---|
| Speech-to-text (Vosk, offline, limited vocabulary) | `voice_service/stt.py` |
| Intent network (bag of words → 32 ReLU → softmax) | `voice_service/intent_net.py` |
| Training (~2 100 generated sentences, < 1 s) | `voice_service/train_intent_net.py` |
| Place + command parser | `voice_service/command_parser.py` |

There is deliberately no voice "stop": use **Cancel Task** or **E-STOP** on the dashboard, or the button on the robot.

### Camera and AprilTags

`camera_node` captures once and splits the stream: hardware H.264 goes to MediaMTX (WebRTC to the dashboard), and 10 fps grayscale goes to `apriltag_detector`, which feeds `place_registry` and the boxes drawn on the video.

Calibrate the camera once for accurate tag distances (9×6 chessboard):

```bash
ros2 run camera_calibration cameracalibrator --size 9x6 --square 0.025 --ros-args -r image:=/camera/image_raw -r camera:=/camera
```

Pass the camera mount position at launch, for example `cam_x:=0.10 cam_z:=0.15 cam_pitch:=0.1` (metres, radians, tilted down = positive).

### Task behaviour

| Robot state | Push-to-Talk | Cancel Task |
|---|---|---|
| IDLE, WAITING, TASK FAILED | enabled | — |
| EXECUTING | disabled | enabled |
| CANCELLING, ESTOPPED | disabled | disabled |

When a task finishes the robot is **WAITING** for 10 s, then returns home. If the way stays blocked for 10 s it shows **TASK FAILED** and holds position.

### Work on the dashboard without the robot

```bash
./run_laptop.sh mock
```

Then open http://localhost:8000 (add `?dev=1` for a typing box and test tools).

### Tests

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 .venv/bin/python -m pytest tests
```
