# STM32 motor controller firmware (NUCLEO-F303RE)

The real-time layer of the inspection robot.
- It takes motor power commands from the Raspberry Pi over USB, ramps them smoothly and drives the L298N.
- It reads the HC-SR04 ultrasonic sensor and refuses to drive forward closer than 20 cm.
- It counts the two wheel speed sensors so the Pi knows the real distance driven.
- It latches an E-stop from the red E-stop button, the blue button, or when the Pi asks.
- Motor power is capped at 60 % (about 6 V from the 12 V battery).
- It stops the motors if the Pi goes quiet for 300 ms, and a watchdog resets the chip if it hangs.

**Wiring, flashing and setup are in the main [SETUP.md](../SETUP.md#2-wiring).** This page covers the firmware itself.

## Flash

The ready-made firmware is `prebuilt/rover_motor_ctrl.bin`. Copy it to the `NOD_F303RE` USB drive that appears when the Nucleo is plugged in.

## Build after changing settings

All settings are in `Core/Inc/config.h`:
- `USE_SPEED_SENSORS` and `SPEED_SENSOR_SLOTS`
- `MAX_DUTY`
- `MOTOR_*_INVERT`
- `DUTY_RAMP_PER_S`
- `OBSTACLE_STOP_MM`
- `ESTOP_EXTERNAL_ENABLED`
- `CMD_TIMEOUT_MS`

```bash
sudo apt install gcc-arm-none-eabi libnewlib-arm-none-eabi stlink-tools cmake
```
```bash
cmake -S . -B build && cmake --build build
```
```bash
cp build/rover_motor_ctrl.bin /media/$USER/NOD_F303RE/
```

`drivers/` holds ST's HAL, the device headers and the CMSIS core, from STMicroelectronics' and ARM's GitHub repositories.

## Test from a PC (wheels off the ground)

```bash
python3 tools/link_test.py
```
```bash
python3 tools/link_test.py --reset --pwm 0.5 0.5 --time 2
```
```bash
python3 tools/link_test.py --estop
```

## Pins

| Pin | Use |
|---|---|
| PA8 / PA9 | TIM1 CH1/CH2 PWM 1 kHz → L298N ENA / ENB |
| PB0 / PB1 | L298N IN1 / IN2 (left) |
| PC0 / PC1 | L298N IN3 / IN4 (right) |
| PB7 | HC-SR04 Trig (10 µs pulse every 60 ms) |
| PB6 | HC-SR04 Echo → TIM4 CH1, PWM-input capture at 1 MHz (5 V-tolerant pin) |
| PC13 | Blue button = E-stop |
| PC10 | Red momentary E-stop button to GND: pressed = stop (`ESTOP_EXTERNAL_NC 1` for a normally-closed switch) |
| PA5 | LED: solid = driving, slow = waiting for Pi, double = obstacle, fast = E-stop |
| PA2 / PA3 | USART2 → ST-LINK USB virtual COM port, 115200 baud |
| PA0 / PA6 | Left / right speed sensor D0 → TIM2 / TIM3 CH1, counting both edges (40 per wheel turn) |

## Protocol

Frames are `AA 55 <type> <len> <payload> <crc8>`. The CRC is CRC-8, polynomial 0x07, over type, len and payload, and fields are little-endian. The Pi side is `robot_ws/src/stm32_bridge/stm32_bridge/protocol.py`.

| Dir | Type | Payload |
|---|---|---|
| Pi→MCU | 0x01 VEL | int16 L, R (mrad/s), feed-forward only without encoders |
| Pi→MCU | 0x02 PWM | int16 L, R (‰ duty) |
| Pi→MCU | 0x03 ESTOP_RESET | – (refused while a button is pressed) |
| Pi→MCU | 0x04 SET_PID | float kp, ki, kf |
| Pi→MCU | 0x05 ESTOP | – |
| Pi→MCU | 0x06 PING | – → INFO |
| MCU→Pi | 0x81 STATE, 50 Hz | u32 ms, i32 ticksL, ticksR, i16 velL, velR, dutyL, dutyR, u8 flags, u16 range_mm |
| MCU→Pi | 0x82 INFO | version, loop Hz, CPR, gains, boot flags |

Flag bits:

| Bit | Meaning |
|---|---|
| 0 | E-stop latched |
| 1 | E-stop button held |
| 2 | Command timeout |
| 3 | PWM mode |
| 4 | Running on the internal clock |
| 5 | Last reset was the watchdog |
| 6 | Obstacle < 20 cm |
| 7 | No closed-loop speed control (true with speed sensors too) |

`range_mm` is 0xFFFF for no reading and 0xFFFE for nothing in range.
