# Voice-Driven Autonomous Inspection Robot: complete project guide (for the viva)

A small four-wheel robot that **maps a room with a LiDAR**, **recognises named stations from printed AprilTags**, and then **drives itself to them on spoken commands**, such as "go to P L C one" or "inspect station three". It streams live video to a web dashboard. Several independent layers keep it safe: an STM32 microcontroller, a ROS 2 safety supervisor, and hardware and software E-stops.

This document explains **what we built, how every part works, why we chose it, which problems we hit and how we solved them, and how to run and test it**. The last section has likely viva questions with short answers.

Related documents: [SETUP.md](SETUP.md) (wiring and step-by-step use), [RUNNING.md](RUNNING.md) (exact commands), [INTEGRATION_GUIDE.md](INTEGRATION_GUIDE.md) (topics, TF, interfaces), [PROJECT_STATUS.md](PROJECT_STATUS.md) (status and limitations).

---

## 1. What the robot does (demo flow)

1. **Mapping (once per room, human-driven).** Start the robot in mapping mode and drive it with the **arrow keys** on the dashboard (Enter = brake). The LiDAR builds a 2-D map (SLAM), and every AprilTag the camera sees is stored as a named place, for example tag 0 becomes "PLC1". Press **Save map & places**.
2. **Autonomous operation (every time after).** Start in navigation mode. The robot localises itself on the saved map (AMCL). Hold **Push to talk** and say "go to P L C one", "inspect station three", "go to the cobot", "patrol" or "go home".
3. The laptop turns speech into a command: speech-to-text, then a **neural network** for the intent, then a parser for the place. The Pi plans a path (Nav2), drives there while avoiding obstacles (LiDAR + ultrasonic), and, for "inspect", waits 10 s with the live video before **returning home by itself**.
4. **At any time:** the red E-stop button, the dashboard E-STOP or a lost connection stops the motors instantly.

---

## 2. System architecture

```
 LAPTOP (Ubuntu 22.04)                         RASPBERRY PI 4 (Ubuntu 22.04, ROS 2 Humble)
 ┌───────────────────────────┐  Wi-Fi         ┌─────────────────────────────────────────────────┐
 │ Web dashboard (React)     │  WebSocket     │ robot_gateway ── commands ──► task_manager     │
 │  live video · map · voice │◄─────────────► │      │                          │ NavigateToPose│
 │  arrow-key driving        │  :8765         │      ▼ /cmd_vel_unsafe          ▼               │
 │                           │  WebRTC :8889  │ safety_supervisor ◄── Nav2 (planner, controller,│
 │ voice_service (Python)    │◄────────────── │   │ /cmd_vel           costmaps, AMCL)           │
 │  Vosk speech-to-text      │  MediaMTX      │   ▼                     ▲      ▲                │
 │  NumPy intent network     │                │ stm32_bridge ──/odom────┘      │ /scan          │
 │  command parser           │                │   │  ▲ /imu        slam_toolbox / AMCL ◄─ RPLIDAR│
 └───────────────────────────┘                │   │  └── robot_imu (MPU-6050, I2C)              │
                                              │   │      camera_node ─► apriltag_detector       │
                                              │   │                     ─► place_registry       │
                                              └───┼─────────────────────────────────────────────┘
                                                  │ USB serial 115200 baud, framed + CRC-8
                                              ┌───▼─────────────────────────────────────────────┐
                                              │ STM32 NUCLEO-F303RE (firmware 1.5, 100 Hz loop) │
                                              │ L298N motor driver (1 kHz PWM) · 2 speed sensors│
                                              │ HC-SR04 ultrasonic · red E-stop · watchdog      │
                                              └─────────────────────────────────────────────────┘
```

**Why three computers?**
- **The STM32 does hard real time.** It runs a 100 Hz motor loop, latches the E-stop within microseconds, and blocks obstacles itself. It keeps the robot safe even if Linux freezes.
- **The Pi does robotics.** It runs ROS 2, SLAM, navigation and the sensors.
- **The laptop does the heavy, non-safety work:** speech recognition, the neural network and the dashboard UI. That keeps the Pi's CPU free for navigation.

---

## 3. Hardware

| Part | Model | Role |
|---|---|---|
| Main computer | Raspberry Pi 4 (Ubuntu 22.04, ROS 2 Humble) | SLAM, navigation, sensors, camera, gateway |
| Microcontroller | STM32 NUCLEO-F303RE (Cortex-M4, 72 MHz) | motor control, safety, ultrasonic, speed sensors |
| Motor driver | L298N dual H-bridge | drives left and right motor pairs |
| Motors | 4 × yellow TT gear motors, 65 mm wheels (skid steer) | locomotion |
| LiDAR | Slamtec RPLIDAR A2M12 (12 m, ~10 Hz, 256000 baud) | mapping, localisation, obstacles |
| Camera | Pi Camera (OV5647), CSI | live video, AprilTag detection |
| IMU | GY-521 (MPU-6050) on I2C bus 3 | gyro for turning rate |
| Ultrasonic | HC-SR04 (front, 7.2 cm high) | low obstacles the LiDAR can't see |
| Wheel speed sensors | 2 × slotted optical (20-slot discs) | distance travelled (odometry) |
| E-stop | red momentary push button (normally open) | hardware emergency stop |
| Power | 12 V 4000 mAh battery → L298N (motors); power bank → Pi | separate motor and logic supplies |

**Measured geometry** (metres, from the robot centre on the floor: x forward, y left, z up). These values are in the URDF, `robot.launch.py` and `nav2.yaml`.

| Item | Value |
|---|---|
| Chassis | 0.245 × 0.145 m, decks 0.042 m and 0.074 m above the floor |
| Wheel radius | 0.0325 m |
| LiDAR scan plane | x 0.06 (to re-measure), z 0.135; cable to the back, so `lidar_yaw` = π |
| Camera | z 0.114; x 0.06, y −0.07 and ~6° up are from before the rebuild (to re-measure) |
| Ultrasonic | z 0.072; x 0.125 (to re-measure) |
| IMU | x 0.0, z 0.08, flat, chip up |
| Nav2 footprint | rectangle ±0.128 × ±0.085 m (chassis + wheels + 5 mm) |

**Wiring summary.** Full tables are in SETUP.md §2.
- **STM32 → L298N:**
  - ENA = PA8 (CN10-23), ENB = PA9 (CN10-21), as PWM
  - IN1 = PB0, IN2 = PB1, IN3 = PC0, IN4 = PC1, for direction
  - **common GND to CN7-20**
- **Speed sensors** D0 → PA0 / PA6, on 3.3 V. **Ultrasonic:** Trig PB7, Echo PB6 (a 5 V-tolerant pin). **E-stop:** PC10 to GND.
- **Pi:**
  - IMU on pins 1 (3.3 V), 7 (SDA, GPIO4), 29 (SCL, GPIO5) and 9 (GND), using `dtoverlay=i2c3`
  - STM32 and LiDAR on USB
  - camera on CSI
  - fan on pins 4/6
- **Power:** battery straight to the L298N 12 V input (**not** through a 5 V buck; see §11). The Pi runs from a power bank. The two systems share only a ground.

---

## 4. STM32 firmware (C, STM32 HAL, CMake)

Source: `stm32_firmware/Core/Src/`. Version **1.5**. Built with `arm-none-eabi-gcc` and flashed with `st-flash`.

| Module | What it does | Key technique |
|---|---|---|
| `main.c` | init order, main loop, LED patterns, independent watchdog (~500 ms) | motors are initialised **first** so their pins are LOW at boot |
| `clock.c` | 72 MHz from HSE (falls back to HSI) | PLL configuration |
| `motor.c` | L298N driver: PWM on TIM1 CH1/CH2 (PA8/PA9), direction GPIOs | **1 kHz PWM** with a prescaled 16-bit timer; duty clamped to `MAX_DUTY` 0.60 |
| `control.c` | **100 Hz control loop** (TIM6 interrupt) | duty ramp limit (2.5/s), instant stop on E-stop or timeout, 20 cm forward obstacle block |
| `encoder.c` | speed sensors: TIM2 (PA0) and TIM3 (PA6) count slot edges in hardware | timer "external clock mode 1" on both edges, with a 14 µs digital filter → 40 counts per wheel turn |
| `ultrasonic.c` | HC-SR04: 15 µs trigger every 60 ms; echo width measured by TIM4 input capture | "PWM input" mode: rising edge resets the counter, falling edge captures the width → distance = µs × 343 / 2000 mm |
| `estop.c` | red button (PC10) and blue button (PC13) | EXTI interrupt (highest priority) **plus** a 200 µs noise filter; latching |
| `link.c` | serial protocol to the Pi over USB (USART2 via ST-LINK) | DMA receive into a ring buffer; frame parser with CRC-8 |

### Control loop (every 10 ms)
1. Read the speed-sensor counts.
2. If the E-stop pin is active → latch.
3. If no command arrived for **300 ms** → stop (the Pi died or the cable came out).
4. Ultrasonic below **20 cm** → remove forward motion, keep turning and reversing.
5. Ramp the duty smoothly, never faster than 2.5/s, but stops are instant.
6. Apply it to the motors (capped at 60 %).

### Serial protocol
Frames are `0xAA 0x55 | type | length | payload | CRC-8 (polynomial 0x07)`.

| Direction | Messages |
|---|---|
| Pi → STM32 | `0x01` wheel velocity · `0x02` PWM duty (±1000 ‰) · `0x03` E-stop reset · `0x05` E-stop · `0x06` ping |
| STM32 → Pi | `0x81` state at 50 Hz (ms timestamp, tick counts, duties, flags, ultrasonic range) · `0x82` info (firmware version, loop rate, counts per rev) |

**Safety in firmware, independent of the Pi:**
- 60 % power cap
- 300 ms command timeout
- E-stop latch that only a reset command can clear, and only when the button is released
- 20 cm ultrasonic forward block
- hardware watchdog
- on any fault (HardFault) the PWM outputs are killed at register level

---

## 5. Raspberry Pi software (ROS 2 Humble, Python)

| Package | Nodes | Purpose |
|---|---|---|
| `robot_bringup` | launch files + configs | `robot.launch.py` starts everything; `mode:=mapping` or navigation; `hardware:=mock` for simulation |
| `robot_description` | `robot_state_publisher` | URDF/Xacro model: every sensor frame (TF) from the measured positions |
| `stm32_bridge` | `stm32_bridge` | **Hardware abstraction:** `/cmd_vel` → motor commands; wheel ticks + IMU → `/odom` + TF; ultrasonic; E-stop handshake |
| `robot_imu` | `mpu6050` | MPU-6050 driver; automatic gyro-bias calibration when still |
| `robot_vision` | `camera_node`, `apriltag_detector` | one camera capture → hardware H.264 to the dashboard + grey frames to the tag detector |
| `task_manager` | `place_registry`, `task_manager`, `goto_place` | the semantic place database; the task state machine (NAVIGATE / INSPECT / PATROL / RETURN); a command-line client |
| `safety_supervisor` | `safety_supervisor` | gates **every** velocity command; software E-stop latch; reset rules; dashboard heartbeat |
| `robot_gateway` | `gateway` | WebSocket server for the dashboard; keyboard driving (mapping); save map |
| `nav_lite` | `nav_lite` | fallback navigation without a LiDAR (straight lines) |
| `robot_mock` | `mock_base` | **simulated robot** with the same topics, for testing without hardware |
| external | `rplidar_ros`, `slam_toolbox`, Nav2 | LiDAR driver, SLAM, navigation stack |

**The velocity chain**, the only way the wheels can be commanded:
```
Nav2 / keyboard ──► /cmd_vel_unsafe ──► safety_supervisor ──► /cmd_vel ──► stm32_bridge ──► STM32 ──► L298N
```

**TF tree:** `map → odom → base_link → laser, imu_link, ultrasonic_link, camera_link → camera_optical_frame`.
- `map → odom` comes from SLAM or AMCL.
- `odom → base_link` comes from the bridge (wheel odometry + IMU).
- All fixed sensor frames come from the URDF.

---

## 6. How the robot knows where it is

### 6.1 Odometry (`stm32_bridge`)
- **Distance:** 40 counts per wheel turn (20 slots × both edges). One count = 2π·0.0325 / 40 ≈ **5.1 mm** of travel. Ticks are cumulative, so no distance is lost even if messages are skipped.
- **Direction:** the optical sensors can't tell direction, so the STM32 signs each count with the direction of the motor power it applies.
- **Turning:** a skid-steer robot's wheels slip when it turns, so wheel-based turning estimates are poor. The **IMU gyro (z axis)** measures the real turning rate. The bridge integrates it for the heading and falls back to the wheels if the IMU goes silent.
- **Gyro bias:** the MPU-6050 reads a small rotation even when still (about −1.7°/s here). The node measures this during 2 s of stillness at start-up and keeps re-measuring whenever the robot is still.

### 6.2 SLAM: building the map (`slam_toolbox`, online asynchronous)
- **Graph-based SLAM:**
  - each LiDAR scan becomes a node in a pose graph, added every 15 cm or 0.25 rad of movement
  - consecutive scans are aligned by **scan matching**, which corrects the odometry
  - when the robot returns somewhere it has been, **loop closure** adds a constraint, and the graph is optimised (Ceres solver) to remove accumulated drift
- **Output:** an occupancy grid at 5 cm per cell, saved as `~/maps/map.pgm/.yaml`, plus the pose graph.

### 6.3 Localisation on the saved map (AMCL)
- **Adaptive Monte Carlo Localisation:** a **particle filter** with 300–1500 particles, each one a guess of the robot pose.
- **Each step:**
  - particles move with the odometry plus noise (skid-steer rotation noise set high)
  - they are weighted by how well the LiDAR scan fits the map (likely-field model)
  - they are resampled
- **Output:** the `map → odom` correction.
- **Start-up:** the robot starts at Home (0, 0, 0), or you set its pose with "2D Pose Estimate" in RViz.

---

## 7. Autonomous navigation (Nav2)

| Component | Choice | Settings |
|---|---|---|
| Global planner | **NavFn** (Dijkstra/A* on the costmap) | plans through unknown space if needed |
| Controller | **Regulated Pure Pursuit** | 0.15 m/s, 0.35 m lookahead, slows near obstacles and in turns, rotates to the path heading first |
| Costmaps | global (static map + LiDAR) and local (3 × 3 m rolling, LiDAR + **ultrasonic range layer**) | 5 cm cells, rectangular footprint, 0.30 m inflation |
| Behaviours | spin, back up, wait | used by the behaviour tree when stuck |
| Velocity smoother | limits acceleration | output goes to `/cmd_vel_unsafe`, so the safety supervisor still gates it |
| Goal tolerance | 0.10 m position, 0.25 rad heading | |

The **behaviour tree** (bt_navigator) replans every second. If progress stops it clears the costmaps, spins, backs up or waits, then tries again.

---

## 8. Obstacle detection: two sensors, five layers

The LiDAR scans a single plane at **13.5 cm**; the ultrasonic sits **lower, at 7.2 cm**, and also sees glass, which LiDAR beams pass through. Together they cover each other's blind spots.

| Layer | Sensor | When | What it does |
|---|---|---|---|
| 1. Saved map | LiDAR (from mapping) | navigation | the planner routes around known walls and furniture |
| 2. Live costmap | **LiDAR** (360°) + **ultrasonic range layer** (front cone) | navigation | new obstacles are marked with a 30 cm safety margin, and the path is re-planned |
| 3. Collision check | costmap | navigation | Regulated Pure Pursuit stops if a collision is predicted within 1 s |
| 4. Keyboard guard | **LiDAR** (25 cm ahead or behind) + **ultrasonic** (20 cm ahead) | mapping | blocks driving *into* an obstacle; turning is always allowed |
| 5. STM32 block | ultrasonic | **always** | firmware refuses forward motion under 20 cm, even if the Pi has crashed |

**Ultrasonic filtering:** the median of the last 3 readings, because an angled box once read 51 → 165 → 20 cm. "Nothing in range" is published as the sensor's maximum range, so Nav2's range layer clears the cone. The ultrasonic is deliberately kept **out of the saved map**: one bad echo would leave a permanent ghost wall.

---

## 9. AprilTag semantic mapping (named places)

- **Tags:** family **tag36h11**, 40 mm, printed from `apriltag_landmarks_printable.pdf`.

  | ID | Place | ID | Place | ID | Place |
  |---|---|---|---|---|---|
  | 0 | PLC1 | 4 | PID2 | 8 | Station2 |
  | 1 | PLC2 | 5 | PID3 | 9 | Station3 |
  | 2 | PLC3 | 6 | Cobot | 10 | Station4 |
  | 3 | PID1 | 7 | Station1 | 11 | Home |

- **Detection (`apriltag_detector`):**
  - OpenCV's AprilTag detector finds the 4 corners
  - `solvePnP` with the tag size and the camera intrinsics gives the tag's 3-D pose relative to the camera
  - the result is published as TF `camera_optical_frame → tag_<id>`
- **Place registry (`place_registry`):**
  - looks up `map → tag_<id>` and computes a **goal pose 0.6 m in front of the tag, facing it**
  - **validation:** ignores sightings beyond 1.5 m or seen too obliquely, and needs **5 consistent sightings** (within 0.3 m) before adding a place
  - in mapping mode, further sightings refine the position by running average
- **Persistence:** `~/robot_places.yaml`, written atomically within 1 s of any change, with `samples` and `updated` fields. ROS services `/places/save` and `/places/reload`, topics `/places/mark_here` and `/places/delete`.

---

## 10. Voice commands and the neural network (laptop)

```
microphone ─► Vosk speech-to-text ─► mask place names ─► intent network ─► parser ─► {"intent": "NAVIGATE", "destination": "PLC1"}
              (grammar = command      ("go to <place>")   (NumPy MLP)        (place,
               words + place words)                                          validation)
```

1. **Speech-to-text:** Vosk (offline Kaldi model). It is restricted to a **grammar** of the command words plus the place words, which makes recognition much more accurate. Acronyms can be spelled out ("p l c one"). "Cobot" isn't in Vosk's vocabulary, so "co bot" and "cobalt" are accepted as aliases.
2. **Place masking:** the parser finds the place in the sentence and replaces it with `<place>`.
   - Spoken numbers are normalised ("plc one" → "plc 1").
   - Near-misses are fuzzy-matched ("station too" → Station2).
   - **A number must match exactly**, so "PLC four" is rejected rather than snapped to PLC1.
3. **Intent network:** a multilayer perceptron in **pure NumPy**: bag of words + bigrams (920-word vocabulary) → Dense(32, ReLU) → Dense(5, softmax) → **NAVIGATE / INSPECT / PATROL / RETURN / UNKNOWN**. About 30 k parameters, under 1 ms per command.
   - **Training data** is generated from templates with synonyms, filler words and noise, about 2,600 sentences. The UNKNOWN class includes talk about the machines ("turn off the PLC", "is the cobot running") so remarks aren't mistaken for driving commands.
   - **Result:** 99 % validation accuracy, and 80/80 on a test of all 12 place names in 6 phrasings plus negatives.
   - **Why masking matters:** the network learns sentence *patterns*, so **new place names never need retraining**.
4. **Parser and validation:** builds the command, rejects low-confidence (< 0.6) or incomplete commands, and refuses "stop" by voice (use the E-stop instead).
5. The dashboard sends the command to the robot. The task manager checks the place exists: an unmapped tag gets "has a tag but isn't mapped yet".

---

## 11. Dashboard (React + TypeScript, laptop browser)

- **Live video:**
  - the Pi's hardware H.264 encoder publishes to **MediaMTX**, and the browser plays it over **WebRTC (WHEP)**: low latency at 30 fps
  - the same camera capture also feeds the tag detector (GStreamer `tee`), so the camera is opened once
- **Map:** the occupancy grid, the robot pose, the planned path, live LiDAR obstacles, places and Home.
- **Voice:** hold Push-to-talk or Space; audio is streamed to the laptop's voice service.
- **Keyboard driving (mapping mode only):**
  - ↑ ↓ drive, ← → turn, **Enter = brake**, + / − speed
  - while a key is held the browser sends 10 messages a second; the robot stops 0.5 s after they stop (key released, tab hidden, connection lost)
- **Save map & places** button (mapping mode).
- **E-STOP** button, plus "hold 2 s to reset" with the reset rules shown.
- Messages are JSON over WebSocket (`docs/protocol.md`). The dashboard sends a heartbeat; if it disappears while the robot moves, the robot E-stops.

---

## 12. Safety architecture

| Layer | Where | Reaction time | Triggers |
|---|---|---|---|
| Red E-stop button | STM32 interrupt | < 1 ms | press; latches until reset |
| STM32 command timeout | STM32 | 300 ms | Pi silent or USB unplugged |
| STM32 obstacle block | STM32 | 10 ms | ultrasonic < 20 cm (forward only) |
| Watchdog | STM32 | ~500 ms | firmware hang |
| Safety supervisor | Pi | ~50 ms | dashboard E-STOP, heartbeat loss while moving, physical button, STM32 disconnected |
| Nav2 collision check | Pi | ~100 ms | predicted collision |

**Reset handshake:** a reset is only allowed when the button is released and the robot is stationary. The supervisor enables the motors, the bridge sends a reset to the STM32, and the supervisor waits for the STM32 to confirm its latch is clear (up to 3 s; normally 0.15 s). Otherwise everything stays latched.

---

## 13. Testing

| Level | What | Result |
|---|---|---|
| Unit tests (`pytest`, 53 tests) | serial protocol, kinematics, safety core, task state machine, parser, **trained network on all 12 names**, keyboard guard, IMU decoding, simulated world | all pass |
| Static checks | `colcon build` of all 10 packages; `check_urdf`; every launch combination expanded (real/mock × mapping/navigation × LiDAR on/off) and every program checked to exist; topic publisher/subscriber/type cross-check | all pass |
| Simulation (`hardware:=mock`) | keyboard driving through the gateway: drives, stops when released, stops 25 cm from a wall, turns while blocked, Enter brakes | all pass |
| Hardware: STM32 | motors both directions with speed control; 40 counts per turn; red button latch and reset; ultrasonic 7–36 cm tracking; forward block with reverse allowed | all pass |
| Hardware: Pi | LiDAR 10–11 Hz, health Good; IMU found and calibrated; camera 30 fps to the dashboard; full TF tree; E-stop reset 4/4 in ~0.15 s; 3/3 clean start-ups; no LiDAR self-hits | all pass |
| Health check | `scripts/robot_health.py`: one command checks every sensor, TF, safety state and LiDAR direction | "ALL OK" |

---

## 14. Problems we faced and how we solved them

These make good viva material: each is a real fault, how we diagnosed it, and the fix.

1. **Motors didn't turn under PWM, but did with the ENA jumpers on.**
   - **Diagnosis:** we isolated each part in turn:
     - the jumper caps on (full power) → the motors spun
     - plain on/off pins from the STM32 (a diagnostic firmware) → the motors spun
     - 1 kHz PWM → the motors spun, with speed control
     - 20 kHz PWM → nothing
   - **Cause:** the L298N's old bipolar transistors switch too slowly for **20 kHz** PWM.
   - **Fix:** 1 kHz PWM (with a timer prescaler, because the 16-bit timer would otherwise overflow at low frequencies).
2. **The motor driver was fed 5 V from a buck converter.** After the L298N's ~2 V loss and the 60 % cap, the motors got ~1 V and couldn't start. **Fix:** feed the L298N straight from the 12 V battery.
3. **False E-stops while the motors ran.** Motor noise put microsecond spikes on the long button wires, and any instant LOW latched the stop. **Fix (firmware 1.4):** a pin only counts as pressed if it stays LOW across a 200 µs sampling window. A real press is milliseconds long, so the response is still under 1 ms.
4. **The E-stop reset never succeeded.**
   - **Diagnosis:** we logged the handshake timeline. The STM32 cleared its latch promptly, but the bridge noticed **3 s late**.
   - **Cause:** the bridge processed every one of the 50 messages a second (odometry, TF, topics), fell behind on the busy Pi, and acted on stale data.
   - **Fix:** read everything waiting and act on the newest state only; a button press in a skipped state is still reported. Resets now confirm in ~0.15 s.
5. **The robot was E-stopped at every start-up.** A race: the bridge sent a precautionary E-stop before the supervisor's first "enabled" message arrived. **Fix:** send nothing while the safety state is unknown; the STM32's 300 ms timeout already keeps the motors off.
6. **The camera stream stalled after ~4 frames.** GStreamer picked YUY2, and converting it held the camera driver's few buffers once the RTSP output was attached. **Fix:** request I420, the encoder's native format.
7. **The motor bridge crashed at start.** `ticks_per_rev: 40` in YAML is an integer, but the code declared a float. **Fix:** `40.0`, and we cross-checked every parameter's type.
8. **The IMU kept disappearing from I2C.** A loose jumper (it worked for ~80 s, then vanished from `i2cdetect`). **Fix:** reseat and secure the wires. The IMU sits on bus 3 (pins 7/29) via `dtoverlay=i2c3`.
9. **Flashing by drag-and-drop failed** ("failed to reset/halt the target MCU"). **Fix:** flash with `st-flash`, which connects directly over SWD.
10. **The Echo pin could be damaged.** The HC-SR04 outputs 5 V, and on the STM32 a pin is only 5 V-tolerant with its pull resistors **off**. **Fix (firmware 1.5):** the pull-down is removed.
11. **The Pi's CPU was at ~98 %.** **Fix:**
    - tag detection 10 → 5 fps
    - odometry published at 20 Hz (still integrated every update)
    - IMU 100 → 50 Hz
    - gateway pose updates at 10 Hz

    The LiDAR went from 6.7 to 11.5 Hz.
12. **The tag IDs changed** when the printed sheet arrived (PLC1 = 0 … Home = 11). **Fix:** one table in `places.yaml`; the live places file is re-synced at every launch, and recorded positions are kept.

---

## 15. How to run (short version)

The full steps are in RUNNING.md.

**On the Pi:**
```bash
bash ~/dashboard_robotics/scripts/robot_start.sh mapping
```
**On the laptop:**
```bash
cd ~/stm32/dashboard_robotics && ./run_laptop.sh
```
Open `http://localhost:8000/?robot=raspberrypi.local`. Drive with the arrow keys (Enter = brake), drive past every tag, then press **Save map & places**.

**On the Pi, the autonomous run:**
```bash
bash ~/dashboard_robotics/scripts/robot_stop.sh && bash ~/dashboard_robotics/scripts/robot_start.sh
```
Then speak: "go to P L C one", "inspect station three", "go home".

**Health check (on the Pi, while running):**
```bash
python3 ~/dashboard_robotics/scripts/robot_health.py
```
**Simulation without hardware:**
```bash
ros2 launch robot_bringup robot.launch.py hardware:=mock mode:=mapping
```

---

## 16. Known limitations and future work

- **One LiDAR plane:** objects lower than about 13.5 cm are seen only by the ultrasonic, and only in front. Future: a second low ultrasonic at the rear, or a depth camera.
- **Skid-steer odometry** slips; the IMU corrects heading, AMCL and SLAM correct position.
- **The speed sensors have no direction**, so wheels pushed by hand count as forward. Future: quadrature encoders (the firmware already supports them: `USE_ENCODERS`).
- **40 mm tags** are reliable only to ~1.5 m. Bigger prints read farther.
- **The camera isn't calibrated yet**, so tag distances are estimated from the lens's field of view. Calibrate with `camera_calibration` and a checkerboard.
- **CPU:** the Pi 4 runs near its limit with everything on. Python ROS nodes cost 20–40 % each in executor overhead. Future: rewrite hot nodes in C++, or use a Pi 5.
- **Voice:** stopping by voice is deliberately not supported (latency and safety).

---

## 17. Likely viva questions (with short answers)

1. **Why an STM32 as well as a Raspberry Pi?** Linux isn't real-time, and it can freeze. The STM32 runs a deterministic 100 Hz motor loop and the safety functions (E-stop latch, 300 ms timeout, obstacle block, watchdog) independently of the Pi.
2. **What is SLAM?** Simultaneous Localisation and Mapping: building a map while estimating your position in it. We use slam_toolbox's pose-graph SLAM with scan matching and loop closure.
3. **SLAM vs AMCL?** SLAM builds the map (mapping mode). AMCL is a particle filter that localises on an *existing* map (navigation mode).
4. **What is a costmap and inflation?** A grid of the cost of being at each cell. Obstacles are lethal; inflation adds a decreasing cost around them, so paths keep a safety distance.
5. **How does Pure Pursuit work?** It picks a point on the path one lookahead distance ahead and steers along the circular arc to reach it. "Regulated" slows down near obstacles and in sharp turns.
6. **How do you get odometry?** Optical speed sensors count 40 edges per wheel turn (≈5 mm each). The IMU gyro gives the turning rate, because skid-steer wheels slip when turning.
7. **What is TF?** ROS's tree of coordinate frames. We need it to transform a LiDAR point or a tag pose into the map frame. Our tree is map → odom → base_link → sensors.
8. **How is a tag turned into a goal?** solvePnP gives the tag's pose relative to the camera. TF transforms it into the map. The goal is 0.6 m in front of the tag, facing it, after 5 consistent sightings.
9. **Why mask place names before the neural network?** So the network learns command patterns, not names. New places work without retraining, and the place is read exactly by the parser.
10. **Why a small MLP instead of a big language model?** Commands are a tiny closed domain. A 30 k-parameter network is accurate (99 %), runs in < 1 ms offline, and is explainable. Speech-to-text uses a grammar for accuracy.
11. **How is speech made robust?** Vosk is restricted to a grammar of the command and place words. Spoken numbers are normalised, near-misses fuzzy-matched, numbers must match exactly, and confidence thresholds apply.
12. **What happens if Wi-Fi drops while moving?** The dashboard heartbeat stops, so the safety supervisor E-stops within 1 s. If the Pi itself dies, the STM32 stops the motors after 300 ms without commands.
13. **Why 1 kHz PWM and not 20 kHz?** The L298N's bipolar transistors switch too slowly: at 20 kHz almost nothing reaches the motors. We proved it with an on/off firmware and a 1 kHz firmware.
14. **Why the 60 % power cap?** 12 V minus ~2 V lost in the L298N is ~10 V at 100 %. The TT motors are rated 3–6 V, and 60 % gives ~6 V.
15. **How does the E-stop work end to end?** The button pulls PC10 low. The EXTI interrupt checks it isn't noise (200 µs) and latches; the motors stop at once. The bridge reports it to the supervisor, which latches too. A reset needs the button released, the robot still, and an STM32 confirmation.
16. **Why both a LiDAR and an ultrasonic?** The LiDAR sees 360° but only in one plane at 13.5 cm, and misses glass. The ultrasonic is lower (7.2 cm) and sees low objects and glass in front. Each covers the other's blind spots.
17. **Why keyboard control only for mapping?** Mapping needs a human to decide where to explore and to pass every tag. Afterwards Nav2 drives autonomously, and manual input would only fight it.
18. **How did you test without breaking hardware?** Unit tests, static launch checks, a full simulation (`robot_mock` with a simulated LiDAR, ultrasonic and tags), and then hardware tests with the wheels lifted.
19. **What is the communication between the Pi and the STM32?** USB serial at 115200 baud. Framed binary messages with a sync header, type, length and CRC-8; 50 Hz state from the STM32; commands at 20 Hz from the Pi.
20. **What would you improve?** Quadrature encoders, a calibrated camera, a C++ port of the busy nodes, a rear ultrasonic, and a battery monitor.
