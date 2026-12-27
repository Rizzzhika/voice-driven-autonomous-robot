/* HC-SR04 ultrasonic range sensor.
 * TRIG = PB7 (GPIO, 10 us pulse every ULTRASONIC_PERIOD_MS)
 * ECHO = PB6 = TIM4_CH1 (5 V tolerant). TIM4 runs at 1 MHz in "PWM input" mode:
 *   CH1 captures the rising edge and resets the counter, CH2 captures the falling edge,
 *   so CCR2 = echo pulse width in microseconds. distance_mm = us * 343 / 2000. */
#include "app.h"

static TIM_HandleTypeDef htim4;
static volatile uint16_t range_mm = RANGE_UNKNOWN;
static volatile uint32_t range_ms;      /* when range_mm was measured */
static uint32_t last_ping_ms;

void ultrasonic_init(void)
{
#if ULTRASONIC_ENABLED
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_TIM4_CLK_ENABLE();

  GPIO_InitTypeDef g = {0};
  g.Pin = GPIO_PIN_7;                   /* TRIG */
  g.Mode = GPIO_MODE_OUTPUT_PP;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
  HAL_GPIO_Init(GPIOB, &g);

  g.Pin = GPIO_PIN_6;                   /* ECHO */
  g.Mode = GPIO_MODE_AF_OD;             /* input via AF; OD so we never drive 5 V back */
  g.Pull = GPIO_NOPULL;                 /* PB6 is 5 V tolerant ONLY with its pull-up/down off
                                           (datasheet: FT pins); the HC-SR04 drives it 5 V */
  g.Alternate = GPIO_AF2_TIM4;
  HAL_GPIO_Init(GPIOB, &g);

  htim4.Instance = TIM4;
  htim4.Init.Prescaler = SystemCoreClock / 1000000U - 1U;   /* 1 MHz */
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 0xFFFF;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  HAL_TIM_IC_Init(&htim4);

  TIM_IC_InitTypeDef ic = {0};
  ic.ICPolarity = TIM_ICPOLARITY_RISING;
  ic.ICSelection = TIM_ICSELECTION_DIRECTTI;
  ic.ICPrescaler = TIM_ICPSC_DIV1;
  ic.ICFilter = 4;
  HAL_TIM_IC_ConfigChannel(&htim4, &ic, TIM_CHANNEL_1);
  ic.ICPolarity = TIM_ICPOLARITY_FALLING;
  ic.ICSelection = TIM_ICSELECTION_INDIRECTTI;
  HAL_TIM_IC_ConfigChannel(&htim4, &ic, TIM_CHANNEL_2);

  TIM_SlaveConfigTypeDef sl = {0};
  sl.SlaveMode = TIM_SLAVEMODE_RESET;
  sl.InputTrigger = TIM_TS_TI1FP1;
  sl.TriggerPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  HAL_TIM_SlaveConfigSynchro(&htim4, &sl);

  HAL_NVIC_SetPriority(TIM4_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(TIM4_IRQn);
  HAL_TIM_IC_Start(&htim4, TIM_CHANNEL_1);
  HAL_TIM_IC_Start_IT(&htim4, TIM_CHANNEL_2);
#endif
}

void TIM4_IRQHandler(void)
{
  if (TIM4->SR & TIM_SR_CC2IF) {
    uint32_t us = TIM4->CCR2;           /* reading CCR2 clears CC2IF */
    TIM4->SR = ~(TIM_SR_CC2IF | TIM_SR_CC2OF);
    if (us >= 100 && us < 30000) {      /* ~2 cm .. ~5 m; 38 ms = "nothing in range" */
      range_mm = (uint16_t)(us * 343U / 2000U);
    } else if (us >= 30000) {
      range_mm = RANGE_FAR;
    }
    range_ms = HAL_GetTick();
  }
  TIM4->SR = ~(TIM_SR_UIF | TIM_SR_TIF | TIM_SR_CC1IF | TIM_SR_CC1OF);
}

void ultrasonic_poll(void)
{
#if ULTRASONIC_ENABLED
  uint32_t now = HAL_GetTick();
  if (now - last_ping_ms < ULTRASONIC_PERIOD_MS) return;
  last_ping_ms = now;
  /* 10+ us trigger pulse (busy wait: ~15 us at 72 MHz) */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
  for (volatile int i = 0; i < 180; i++) { }
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
#endif
}

uint16_t ultrasonic_range_mm(void)
{
#if ULTRASONIC_ENABLED
  if (HAL_GetTick() - range_ms > 4 * ULTRASONIC_PERIOD_MS) return RANGE_UNKNOWN; /* stale / unplugged */
  return range_mm;
#else
  return RANGE_UNKNOWN;
#endif
}
