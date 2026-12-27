#include "app.h"
#include <math.h>

#define TWO_PI 6.28318531f

ctrl_state_t g_ctrl;
volatile bool g_state_tx_pending;

static TIM_HandleTypeDef htim6;
static float integ[2];

void control_init(void)
{
  g_ctrl.kp = PID_KP_DEFAULT;
  g_ctrl.ki = PID_KI_DEFAULT;
  g_ctrl.kf = PID_KF_DEFAULT;
#if !USE_ENCODERS
  g_ctrl.kp = g_ctrl.ki = 0.0f;         /* no feedback: VEL mode is feed-forward only */
#endif
  g_ctrl.mode = MODE_VEL;
  g_ctrl.cmd_timeout = true;            /* nothing received yet */
  g_ctrl.estop_latched = estop_pin_active();
}

void control_timer_init(void)
{
  __HAL_RCC_TIM6_CLK_ENABLE();
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = SystemCoreClock / 10000U - 1U;   /* 10 kHz tick */
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 10000U / CONTROL_HZ - 1U;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  HAL_TIM_Base_Init(&htim6);
  HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
  HAL_TIM_Base_Start_IT(&htim6);
}

void TIM6_DAC_IRQHandler(void)
{
  if (TIM6->SR & TIM_SR_UIF) {
    TIM6->SR = ~TIM_SR_UIF;
    control_step();
  }
}

static float clampf(float v, float lim)
{
  return v > lim ? lim : (v < -lim ? -lim : v);
}

void control_step(void)
{
  int32_t d[2];
  encoder_read(&d[0], &d[1]);

#if USE_SPEED_SENSORS
  /* Direction comes from the power we last applied; a coasting wheel keeps the last one. */
  static int8_t dir[2] = {1, 1};
  static int32_t hist[2][SPEED_WINDOW], sum[2];
  static uint8_t h;
  for (int i = 0; i < 2; i++) {
    if (g_ctrl.duty[i] > 0.0f) dir[i] = 1;
    else if (g_ctrl.duty[i] < 0.0f) dir[i] = -1;
    d[i] *= dir[i];
    g_ctrl.ticks[i] += d[i];
    sum[i] += d[i] - hist[i][h];
    hist[i][h] = d[i];
    g_ctrl.vel[i] = (float)sum[i] * (TWO_PI / ENCODER_CPR) * ((float)CONTROL_HZ / SPEED_WINDOW);
  }
  h = (uint8_t)((h + 1u) % SPEED_WINDOW);
#else
  for (int i = 0; i < 2; i++) {
    g_ctrl.ticks[i] += d[i];
    float raw = (float)d[i] * (TWO_PI / ENCODER_CPR) * (float)CONTROL_HZ;
    g_ctrl.vel[i] += VEL_FILTER_ALPHA * (raw - g_ctrl.vel[i]);
  }
#endif

  if (estop_pin_active()) g_ctrl.estop_latched = true;

  if (HAL_GetTick() - g_ctrl.last_cmd_ms > CMD_TIMEOUT_MS) {
    g_ctrl.cmd_timeout = true;
    g_ctrl.target[0] = g_ctrl.target[1] = 0.0f;
  }

  uint16_t range = ultrasonic_range_mm();
  g_ctrl.obstacle = range < OBSTACLE_STOP_MM;   /* UNKNOWN/FAR are large values */

  if (g_ctrl.estop_latched || g_ctrl.cmd_timeout) {
    /* safety stops are instant, no ramp */
    integ[0] = integ[1] = 0.0f;
    g_ctrl.duty[0] = g_ctrl.duty[1] = 0.0f;
    motor_stop_all();
  } else {
    const float dt = 1.0f / (float)CONTROL_HZ;
    float out[2];
    for (int i = 0; i < 2; i++) {
      if (g_ctrl.mode == MODE_PWM) {
        out[i] = g_ctrl.target[i];
        integ[i] = 0.0f;
      } else if (g_ctrl.target[i] == 0.0f) {
        out[i] = 0.0f;                  /* don't fight to hold zero: avoids creep/buzz */
        integ[i] = 0.0f;
      } else {
        float err = g_ctrl.target[i] - g_ctrl.vel[i];
        float ff_p = g_ctrl.kf * g_ctrl.target[i] + g_ctrl.kp * err;
        float next = integ[i] + g_ctrl.ki * err * dt;
        if (fabsf(ff_p + next) < MAX_DUTY) integ[i] = next;   /* anti-windup */
        out[i] = ff_p + integ[i];
      }
      out[i] = clampf(out[i], MAX_DUTY);
    }

    /* Obstacle ahead: remove the forward part of the motion, keep turning/reversing */
    if (g_ctrl.obstacle) {
      float fwd = 0.5f * (out[0] + out[1]);
      if (fwd > 0.0f) { out[0] -= fwd; out[1] -= fwd; }
    }

    /* Ramp limit, but never slower towards zero than the request (so stops are crisp) */
    const float step = DUTY_RAMP_PER_S / (float)CONTROL_HZ;
    for (int i = 0; i < 2; i++) {
      float cur = g_ctrl.duty[i], d = out[i] - cur;
      bool towards_zero = fabsf(out[i]) < fabsf(cur) && (out[i] * cur >= 0.0f);
      if (!towards_zero) d = clampf(d, step);
      g_ctrl.duty[i] = cur + d;
    }
    /* an E-stop EXTI (higher priority) may have fired while we computed */
    __disable_irq();
    if (!g_ctrl.estop_latched) motor_set(g_ctrl.duty[0], g_ctrl.duty[1]);
    __enable_irq();
  }

  g_ctrl.loop_count++;
  if (g_ctrl.loop_count % STATE_TX_DIVIDER == 0) g_state_tx_pending = true;
}

void control_cmd_vel(float l, float r)
{
  __disable_irq();
  g_ctrl.mode = MODE_VEL;
  g_ctrl.target[0] = clampf(l, MAX_WHEEL_RADPS);
  g_ctrl.target[1] = clampf(r, MAX_WHEEL_RADPS);
  g_ctrl.last_cmd_ms = HAL_GetTick();
  g_ctrl.cmd_timeout = false;
  __enable_irq();
}

void control_cmd_pwm(float l, float r)
{
  __disable_irq();
  g_ctrl.mode = MODE_PWM;
  g_ctrl.target[0] = clampf(l, MAX_DUTY);
  g_ctrl.target[1] = clampf(r, MAX_DUTY);
  g_ctrl.last_cmd_ms = HAL_GetTick();
  g_ctrl.cmd_timeout = false;
  __enable_irq();
}

void control_estop(void)
{
  g_ctrl.estop_latched = true;
  motor_stop_all();
}

bool control_estop_reset(void)
{
  bool ok = false;
  __disable_irq();
  if (!estop_pin_active()) {
    g_ctrl.target[0] = g_ctrl.target[1] = 0.0f;
    g_ctrl.estop_latched = false;
    ok = true;
  }
  __enable_irq();
  return ok;
}
