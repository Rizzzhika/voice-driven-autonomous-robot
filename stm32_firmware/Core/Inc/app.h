#ifndef APP_H
#define APP_H

#include "stm32f3xx_hal.h"
#include <stdbool.h>
#include <stdint.h>
#include "config.h"

/* ---- clock.c ---- */
bool clock_init(void);          /* returns false if HSE failed and HSI fallback is used */

/* ---- motor.c ---- (TB6612/L298N style: PWM + IN1/IN2 per motor, STBY) */
void motor_init(void);
void motor_set(float left, float right);   /* duty -1..1 */
void motor_stop_all(void);                 /* coast + standby */

/* ---- encoder.c ---- */
void encoder_init(void);
void encoder_read(int32_t *dl, int32_t *dr); /* ticks since last call */

/* ---- estop.c ---- */
void estop_init(void);
bool estop_pin_active(void);    /* true while a physical stop input is asserted */

/* ---- ultrasonic.c ---- */
#define RANGE_UNKNOWN 0xFFFFu   /* no sensor / no reading */
#define RANGE_FAR     0xFFFEu   /* nothing in range */
void ultrasonic_init(void);
void ultrasonic_poll(void);     /* call from main loop: sends the trigger pulse */
uint16_t ultrasonic_range_mm(void);

/* ---- control.c ---- */
typedef enum { MODE_VEL = 0, MODE_PWM = 1 } ctrl_mode_t;

typedef struct {
  int32_t ticks[2];
  float   vel[2];        /* rad/s, measured */
  float   target[2];     /* rad/s or duty, depending on mode */
  float   duty[2];
  float   kp, ki, kf;
  ctrl_mode_t mode;
  bool    estop_latched;
  bool    cmd_timeout;
  bool    obstacle;      /* ultrasonic says something is closer than OBSTACLE_STOP_MM */
  uint32_t last_cmd_ms;
  volatile uint32_t loop_count;
} ctrl_state_t;

extern ctrl_state_t g_ctrl;
extern volatile bool g_state_tx_pending;

void control_init(void);
void control_timer_init(void);
void control_step(void);        /* called from TIM6 at CONTROL_HZ */
void control_cmd_vel(float l, float r);
void control_cmd_pwm(float l, float r);
void control_estop(void);
bool control_estop_reset(void);

/* ---- link.c ---- */
void link_init(void);
void link_poll(void);           /* parse incoming bytes, call from main loop */
void link_send_state(void);

/* status flag bits in the STATE frame */
#define FLAG_ESTOP_LATCHED   (1u << 0)
#define FLAG_ESTOP_PIN       (1u << 1)
#define FLAG_CMD_TIMEOUT     (1u << 2)
#define FLAG_MODE_PWM        (1u << 3)
#define FLAG_HSE_FAIL        (1u << 4)
#define FLAG_WDG_RESET       (1u << 5)
#define FLAG_OBSTACLE        (1u << 6)
#define FLAG_OPEN_LOOP       (1u << 7)   /* firmware built without encoders */

extern uint8_t g_boot_flags;

#endif
