/* Robot-specific settings. Edit these to match your hardware, then rebuild + flash. */
#ifndef CONFIG_H
#define CONFIG_H

/* ---------- Wheel speed sensors (fitted) ---------- */
/* Two single-channel slotted optical sensors (MH-Sensor-Series, use the D0 pin):
 *   left  D0 -> PA0 (CN7 pin 28),  right D0 -> PA6 (CN10 pin 13),  VCC 3.3 V.
 * Every slot edge is counted (both edges). The sensors can't tell direction, so the
 * STM32 takes the direction from the motor power it is applying. Motors still run
 * open-loop; the counts give the Raspberry Pi real distance for odometry. */
#ifndef USE_SPEED_SENSORS
#define USE_SPEED_SENSORS      1
#endif
#define SPEED_SENSOR_SLOTS     20      /* slots in the encoder disc */
#define SPEED_WINDOW           10      /* speed is averaged over 10 loops = 100 ms */

/* ---------- Quadrature wheel encoders (not fitted) ---------- */
/* For encoder motors with A/B outputs: PA0/PA1 (left), PA6/PA7 (right).
 * Set USE_ENCODERS 1, USE_SPEED_SENSORS 0 and ENCODER_CPR, and use_encoders: true on the Pi. */
#ifndef USE_ENCODERS
#define USE_ENCODERS           0
#endif
#if USE_ENCODERS && USE_SPEED_SENSORS
#error "USE_ENCODERS and USE_SPEED_SENSORS use the same pins: enable only one"
#endif
/* Counts per ONE WHEEL revolution. */
#if USE_SPEED_SENSORS
#define ENCODER_CPR            (2.0f * SPEED_SENSOR_SLOTS)
#else
#define ENCODER_CPR            1320.0f  /* e.g. 11-pulse encoder x4 x 1:30 gearbox */
#endif
#define ENCODER_LEFT_INVERT    0
#define ENCODER_RIGHT_INVERT   1

/* ---------- Motors (L298N) ---------- */
/* Flip one if that side drives backwards when told to go forward. */
#define MOTOR_LEFT_INVERT      0
#define MOTOR_RIGHT_INVERT     0
/* 1 kHz: the L298N's slow bipolar switches can't follow 20 kHz. Tested 2026-11-28: at 20 kHz the
 * motors did not turn at all, at 1 kHz they run with proper speed control. (It whines a little.) */
#ifndef PWM_FREQ_HZ
#define PWM_FREQ_HZ            1000U
#endif
#ifndef MOTOR_EN_GPIO
#define MOTOR_EN_GPIO          0       /* 1 = diagnostic: ENA/ENB plain on/off, no PWM */
#endif
/* Highest motor power, 0..1. 12 V battery - ~2 V L298N loss = ~10 V at 100 %;
 * 0.60 gives ~6 V, the limit of 3-6 V gear motors. Raise only for 9-12 V motors
 * (and change max_duty in robot.yaml to match). */
#ifndef MAX_DUTY                      /* a test build may pass -DMAX_DUTY=1.0f */
#define MAX_DUTY               0.60f
#endif
/* Duty may change at most this much per second (1.0 = 0->full in 1 s).
 * Stops jerks and wheelies; stopping on E-stop / timeout is always instant. */
#define DUTY_RAMP_PER_S        2.5f

/* ---------- Closed-loop speed control (only with USE_ENCODERS 1) ---------- */
#define MAX_WHEEL_RADPS        15.0f
#define CONTROL_HZ             100U
#define STATE_TX_DIVIDER       2U      /* state frame every 2 loops = 50 Hz */
#define VEL_FILTER_ALPHA       0.3f
#define PID_KP_DEFAULT         0.05f
#define PID_KI_DEFAULT         0.40f
#define PID_KF_DEFAULT         (1.0f / MAX_WHEEL_RADPS)

/* ---------- Ultrasonic sensor (HC-SR04) ---------- */
/* TRIG = PB7, ECHO = PB6 (5 V tolerant pin, so the HC-SR04 can be powered from 5 V). */
#define ULTRASONIC_ENABLED     1
/* Forward driving is blocked by the STM32 itself when something is closer than this.
 * Turning on the spot and reversing still work so the robot can get away. */
#define OBSTACLE_STOP_MM       200U
#define ULTRASONIC_PERIOD_MS   60U     /* HC-SR04 needs >= 60 ms between pings */

/* ---------- Safety ---------- */
#define CMD_TIMEOUT_MS         300U    /* motors stop if the Pi goes quiet */
/* External E-stop button on PC10 (CN7 pin 1) and GND (CN7 pin 8).
 * ESTOP_EXTERNAL_NC 0: momentary normally-OPEN button (the red one fitted now):
 *     pressed (pin LOW) = STOP. The stop latches; reset from the dashboard.
 *     A broken wire is NOT detected, so check it now and then.
 * ESTOP_EXTERNAL_NC 1: normally-CLOSED mushroom / latching switch:
 *     open (pin HIGH) = STOP, and a broken wire also stops the robot.
 * Build with -DBENCH_NO_ESTOP=ON (cmake) to ignore it while it isn't wired. */
#ifndef ESTOP_EXTERNAL_ENABLED
#define ESTOP_EXTERNAL_ENABLED 1
#endif
#define ESTOP_EXTERNAL_NC      0
/* Nucleo blue user button (PC13) also works as an E-stop. */
#define ESTOP_USER_BUTTON      1

/* ---------- Link to Raspberry Pi ---------- */
#define LINK_BAUD              115200U

#endif
