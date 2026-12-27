# Voice-Driven Autonomous Inspection Robot

A low-cost indoor robot meant to go to a lab station when you say so ("go to PLC 1 and start inspection"), avoid obstacles on the way and stream live video back to the operator.

It is built across three computers: an **STM32** for real-time motor control and safety, a **Raspberry Pi 4 running ROS 2 Humble** for mapping and navigation, and a **laptop** for speech recognition, a neural-network intent classifier and the web dashboard.

> **Status: partly complete.** The hardware, the safety chain, both obstacle sensors, live video and voice understanding work and were tested on the robot. **The LiDAR map is not yet clean, so autonomous navigation has not been demonstrated.** [Current status](#current-status) gives the details and the evidence for each part.

<p align="center">
  <img src="docs/images/robot.jpg" alt="The robot: RPLIDAR on top, Raspberry Pi 4, STM32 Nucleo, L298N, four TT motors, red E-stop button" width="49%">
  <img src="docs/images/dashboard_mock.png" alt="Operator dashboard with live camera, map, place markers, voice panel and emergency stop" width="49%">
</p>
<p align="center"><sub><b>Left:</b> the robot. <b>Right:</b> the operator dashboard, shown here connected to the included robot simulator.</sub></p>

---

## What we built

| Area | What it does | Main tools |
|---|---|---|
| **Embedded firmware** | 100 Hz control loop, 1 kHz PWM to an L298N, ultrasonic ranging with timer input capture, wheel-speed counting, a latching E-stop (<1 ms, interrupt-driven), 300 ms command watchdog, CRC-8 framed serial link | C, STM32 HAL, CMake, NUCLEO-F303RE |
| **Robot software** | 10 ROS 2 packages: serial bridge and odometry, safety supervisor, task state machine, WebSocket gateway, camera and AprilTag place detection, IMU driver, launch and config | ROS 2 Humble, Python, Nav2, slam_toolbox, RPLIDAR A2 |
| **Voice pipeline** | Offline speech-to-text, then a **NumPy multilayer perceptron written from scratch** (bag of words and bigrams → 32 hidden units → 5 intents), then a parser that rejects unclear commands | Vosk, NumPy |
| **Operator dashboard** | Live WebRTC video, map with places and planned path, push-to-talk, arrow-key driving for mapping, emergency stop with heartbeat | React, TypeScript, Vite, FastAPI |
| **Simulator and tests** | A mock robot (simulated world, camera and tags) so the full stack runs without hardware, plus 62 automated tests | Python, pytest |

About 13,000 lines of our own code (Python, C and TypeScript), not counting vendor libraries.

## System architecture

<p align="center"><img src="docs/images/system_architecture.png" alt="Three-tier architecture: laptop, Raspberry Pi 4, STM32" width="60%"></p>

Each computer does the job it suits best:

- **STM32.** Hard real-time work: motor control, and safety that keeps working even if Linux crashes.
- **Raspberry Pi.** The ROS 2 robotics stack.
- **Laptop.** Heavy work that isn't safety-critical (speech, the neural network and the dashboard), which keeps the Pi's CPU free for navigation.

**Safety, fastest layer first.** The safety layers are:

1. A hardware E-stop button latched in firmware.
2. A 300 ms command timeout.
3. A 20 cm forward block from the ultrasonic, enforced on the STM32.
4. A hardware watchdog.
5. A 60 % motor-power cap.
6. A dashboard E-STOP with a heartbeat check.

Driving resumes only after the STM32 confirms a reset.

## Hardware

<p align="center"><img src="docs/images/circuit_diagram.png" alt="Circuit diagram with STM32 and Raspberry Pi pin connections" width="90%"></p>

| Component | Purpose |
|---|---|
| Raspberry Pi 4 (Ubuntu 22.04, ROS 2 Humble) | SLAM, navigation, camera, gateway |
| STM32 NUCLEO-F303RE | motor control, safety, sensors |
| L298N dual H-bridge, 4 × TT gear motors | skid-steer drive |
| Slamtec RPLIDAR A2M12 | 360° scans for mapping |
| Raspberry Pi Camera v1 | live video, AprilTag detection |
| HC-SR04 ultrasonic | low obstacles and glass the LiDAR misses |
| MPU-6050 IMU, 2 × slotted speed sensors | turn rate and wheel distance (fitted; accuracy not yet verified) |
| Red push button (N.O.) | hardware E-stop |
| 12 V battery (motors) and a 5 V power bank (Pi) | separate supplies with a shared ground |

[SETUP.md](SETUP.md#2-wiring) has the full pin map and wiring tables.

## Current status

We have kept this table to what we measured.

| Function | Status | Evidence |
|---|---|---|
| Motor drive | ✅ Works | both directions, speed control at 1 kHz PWM |
| Emergency stop | ✅ Works | latch and reset 4/4; reset in about 0.15 s |
| Ultrasonic obstacle block | ✅ Works | tracked 7–36 cm; forward blocked, reverse allowed |
| Live video | ✅ Works | 640 × 480 at 30 fps on the dashboard |
| LiDAR driver | ✅ Works | 10–11 Hz; front direction confirmed with a box test |
| Voice understanding | 🟡 Partly | 99 % validation accuracy; 80/80 test sentences (typed input) |
| AprilTag places | 🟡 Partly | 11 of 12 places saved; positions not yet reliable |
| **LiDAR map** | ❌ Not yet | map is scattered: walls appear several times at different angles (below) |
| **Autonomous navigation by voice** | ❌ Not yet | needs a clean map first |
| Software tests | ✅ Works | 62 automated tests pass |

<p align="center"><img src="docs/images/lidar_map_attempt.png" alt="Scattered LiDAR map from a mapping run" width="45%"><br><sub>A mapping run from 28 November 2026. The room boundaries come out doubled and smeared, so Nav2 cannot localise reliably on this map.</sub></p>

### Why the map is scattered (open problem)

We have not yet confirmed the cause. These are the suspects, and what we've done about each:

- **LiDAR mount vibration.** The first mount was tall and wobbly. We rebuilt it lower and firmer.
- **LiDAR orientation in the robot model.** A box test confirmed the front direction. The left/right check is still open.
- **Uncalibrated wheel odometry.** The TT motors run open-loop and the speed sensors can't tell direction, so the odometry that SLAM relies on drifts, especially when turning.
- **Pi CPU load.** It was near 98 % at one point. We lowered sensor rates (the LiDAR rate went from 6.7 to 11.5 Hz) and now map with Nav2 switched off.

## Challenges and what we learned

| Problem | Cause we found | Fix |
|---|---|---|
| Motors didn't turn under PWM | the L298N's slow bipolar transistors can't follow 20 kHz | moved to 1 kHz PWM |
| Motors too weak | a 5 V buck plus the L298N's ~2 V drop left about 1 V at the motors | fed the L298N straight from 12 V |
| Brown-outs | one supply for both motors and the Pi | separate supplies, shared ground |
| False E-stops while driving | motor noise spikes on the button wires | 200 µs input filter; a real press still stops in <1 ms |
| E-stop reset about 3 s late | the Pi bridge processed every queued message and fell behind | act on the newest STM32 state only (0.15 s) |
| Video froze after a few frames | camera pixel format held the driver's buffers | requested I420 instead, giving a steady 30 fps |
| Arrow-key curves became spins | a minimum turning power was applied to every turn | apply it only to spins (unit-tested, not yet checked on the robot) |

The two biggest lessons:

1. **Change one thing at a time.** It found faults faster than guessing.
2. **Keep safety on the microcontroller.** It made every later test safer.

## Next steps

1. Finish the LiDAR orientation check, then map in small stages (a straight line, one turn, a small loop) to find where the map breaks.
2. Calibrate odometry with a 360° IMU turn and a 1 m distance test, or fit quadrature encoders that also sense direction.
3. Build one clean map and demonstrate voice navigation to one place and back home.
4. Calibrate the camera so tag positions, and therefore places, are more accurate.
5. Use a normally-closed mushroom E-stop, which also detects a broken wire, and add a fuse and switch on the battery.

## Try it without the robot

The dashboard, voice pipeline and a simulated robot run on any Linux laptop with Python 3.10+ and Node.js 18+:

```bash
git clone https://github.com/Rizzzhika/voice-driven-autonomous-robot.git
cd voice-driven-autonomous-robot
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt
npm --prefix frontend ci && npm --prefix frontend run build
bash scripts/get_voice_model.sh          # offline speech model, about 41 MB
./run_laptop.sh mock                     # opens the dashboard with the simulated robot
```

To run the tests:

```bash
.venv/bin/python -m pytest -q tests
```

The AprilTag tests are skipped unless OpenCV is installed (`.venv/bin/pip install opencv-python`). If ROS 2 is installed, add `-p no:launch_testing -p no:launch_ros` to that command. The full robot setup (flashing the STM32, setting up the Pi, wiring, mapping and navigation) is in [SETUP.md](SETUP.md) and [RUNNING.md](RUNNING.md).

## Repository layout

```
stm32_firmware/        STM32 firmware (C, CMake); prebuilt/ has a ready-to-flash .bin
robot_ws/src/          ROS 2 packages (bridge, safety, tasks, gateway, vision, IMU, bringup, ...)
voice_service/         speech-to-text, NumPy intent network and its training script, parser, web server
frontend/              operator dashboard (React + TypeScript)
mock_robot/            simulated robot for working without hardware
scripts/               Pi setup, start/stop, sensor and health checks
tests/                 62 pytest tests
docs/                  final report (PDF), presentation, protocol, figures
```

## Documentation

- [Final project report (PDF, 4 pages)](docs/final_report/Group16_Final_Report.pdf)
- [SETUP.md](SETUP.md): hardware, wiring, flashing, Pi and laptop setup, calibration, troubleshooting
- [RUNNING.md](RUNNING.md): the exact commands, in order
- [INTEGRATION_GUIDE.md](INTEGRATION_GUIDE.md): ROS topics, TF tree, interfaces
- [docs/protocol.md](docs/protocol.md): every message between the dashboard and the robot
- [VIVA_GUIDE.md](VIVA_GUIDE.md): an in-depth explanation of every module and design decision
- [PROJECT_STATUS.md](PROJECT_STATUS.md): detailed engineering status

## Team

Built by **Rishika Gupta** ([@Rizzzhika](https://github.com/Rizzzhika)) and **Kashish** as a university mobile robotics project (Group 16), October–December 2026.

## References

1. S. Macenski et al., "The Marathon 2: A Navigation System," IEEE/RSJ IROS, 2020 (Nav2).
2. S. Macenski and I. Jambrecic, "SLAM Toolbox: SLAM for the dynamic world," *JOSS*, 2021.
3. E. Olson, "AprilTag: A robust and flexible visual fiducial system," IEEE ICRA, 2011.
4. STMicroelectronics, UM1724 (Nucleo-64 user manual) and RM0316 (STM32F303 reference manual).
5. Alpha Cephei, Vosk speech recognition toolkit; Open Robotics, ROS 2 Humble documentation.

## License

[MIT](LICENSE). The bundled STM32 HAL and CMSIS libraries in `stm32_firmware/drivers/` keep their own licences.
