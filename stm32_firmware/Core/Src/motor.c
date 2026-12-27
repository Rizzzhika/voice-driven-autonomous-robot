#include "app.h"
#include <math.h>

/* TIM1 CH1 = PA8 (left PWM), TIM1 CH2 = PA9 (right PWM)
 * Left  IN1/IN2 = PB0/PB1, Right IN1/IN2 = PC0/PC1, STBY = PB2 (TB6612 only) */
#define L_IN1_PORT GPIOB
#define L_IN1_PIN  GPIO_PIN_0
#define L_IN2_PORT GPIOB
#define L_IN2_PIN  GPIO_PIN_1
#define R_IN1_PORT GPIOC
#define R_IN1_PIN  GPIO_PIN_0
#define R_IN2_PORT GPIOC
#define R_IN2_PIN  GPIO_PIN_1
#define STBY_PORT  GPIOB
#define STBY_PIN   GPIO_PIN_2

static TIM_HandleTypeDef htim1;
static uint32_t pwm_period;

void motor_init(void)
{
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_TIM1_CLK_ENABLE();

  /* direction + standby pins: start LOW = motors off */
  HAL_GPIO_WritePin(GPIOB, L_IN1_PIN | L_IN2_PIN | STBY_PIN, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOC, R_IN1_PIN | R_IN2_PIN, GPIO_PIN_RESET);
  GPIO_InitTypeDef g = {0};
  g.Mode = GPIO_MODE_OUTPUT_PP;
  g.Pull = GPIO_PULLDOWN;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  g.Pin = L_IN1_PIN | L_IN2_PIN | STBY_PIN;
  HAL_GPIO_Init(GPIOB, &g);
  g.Pin = R_IN1_PIN | R_IN2_PIN;
  HAL_GPIO_Init(GPIOC, &g);

#if MOTOR_EN_GPIO
  /* DIAGNOSTIC build: ENA/ENB as plain on/off outputs, no timer (like the jumper caps, but
   * switched by the STM32). Full power whenever a side should run; no speed control. */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8 | GPIO_PIN_9, GPIO_PIN_RESET);
  g.Pin = GPIO_PIN_8 | GPIO_PIN_9;
  g.Mode = GPIO_MODE_OUTPUT_PP;
  g.Pull = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &g);
  return;
#endif
  g.Pin = GPIO_PIN_8 | GPIO_PIN_9;
  g.Mode = GPIO_MODE_AF_PP;
  g.Speed = GPIO_SPEED_FREQ_HIGH;
  g.Alternate = GPIO_AF6_TIM1;
  HAL_GPIO_Init(GPIOA, &g);

  /* APB2 timer clock = HCLK. TIM1 is 16-bit: prescale so the period fits (needed below ~1.1 kHz). */
  uint32_t psc = (SystemCoreClock / PWM_FREQ_HZ) / 65536U;
  pwm_period = SystemCoreClock / (psc + 1U) / PWM_FREQ_HZ;
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = psc;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = pwm_period - 1;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  HAL_TIM_PWM_Init(&htim1);

  TIM_OC_InitTypeDef oc = {0};
  oc.OCMode = TIM_OCMODE_PWM1;
  oc.Pulse = 0;
  oc.OCPolarity = TIM_OCPOLARITY_HIGH;
  oc.OCIdleState = TIM_OCIDLESTATE_RESET;
  HAL_TIM_PWM_ConfigChannel(&htim1, &oc, TIM_CHANNEL_1);
  HAL_TIM_PWM_ConfigChannel(&htim1, &oc, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);   /* also sets MOE */
}

static void drive(float d, GPIO_TypeDef *p1, uint16_t n1, GPIO_TypeDef *p2, uint16_t n2,
                  uint32_t ch)
{
  if (d > MAX_DUTY) d = MAX_DUTY;
  if (d < -MAX_DUTY) d = -MAX_DUTY;
  HAL_GPIO_WritePin(p1, n1, d > 0.0f ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(p2, n2, d < 0.0f ? GPIO_PIN_SET : GPIO_PIN_RESET);
#if MOTOR_EN_GPIO
  HAL_GPIO_WritePin(GPIOA, ch == TIM_CHANNEL_1 ? GPIO_PIN_8 : GPIO_PIN_9,
                    fabsf(d) > 0.05f ? GPIO_PIN_SET : GPIO_PIN_RESET);
#else
  __HAL_TIM_SET_COMPARE(&htim1, ch, (uint32_t)(fabsf(d) * (float)pwm_period));
#endif
}

void motor_set(float left, float right)
{
  if (MOTOR_LEFT_INVERT)  left = -left;
  if (MOTOR_RIGHT_INVERT) right = -right;
  drive(left,  L_IN1_PORT, L_IN1_PIN, L_IN2_PORT, L_IN2_PIN, TIM_CHANNEL_1);
  drive(right, R_IN1_PORT, R_IN1_PIN, R_IN2_PORT, R_IN2_PIN, TIM_CHANNEL_2);
  HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);
}

void motor_stop_all(void)
{
#if MOTOR_EN_GPIO
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8 | GPIO_PIN_9, GPIO_PIN_RESET);
#else
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
#endif
  HAL_GPIO_WritePin(GPIOB, L_IN1_PIN | L_IN2_PIN | STBY_PIN, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOC, R_IN1_PIN | R_IN2_PIN, GPIO_PIN_RESET);
}
