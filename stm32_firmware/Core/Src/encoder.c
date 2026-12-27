#include "app.h"

/* Left : TIM2 (32-bit), PA0 (+PA1 for quadrature)
 * Right: TIM3 (16-bit), PA6 (+PA7 for quadrature) */
static uint32_t last_l;
static uint16_t last_r;

#if USE_SPEED_SENSORS
/* Single-channel speed sensor: the timer counts every edge on CH1 (external clock
 * mode 1, trigger TI1F_ED) through the strongest input filter (~14 us), which
 * rejects comparator chatter at the slot edges. Counts only go up. */
static void pulse_timer(TIM_TypeDef *t, uint32_t arr)
{
  t->CR1 = TIM_CR1_CKD_1;                                   /* tDTS = 4 / 72 MHz */
  t->PSC = 0;
  t->ARR = arr;
  t->CCMR1 = (1u << TIM_CCMR1_CC1S_Pos) | (15u << TIM_CCMR1_IC1F_Pos);
  t->CCER = 0;
  t->SMCR = (4u << TIM_SMCR_TS_Pos) | (7u << TIM_SMCR_SMS_Pos);   /* TI1F_ED, ext clock */
  t->EGR = TIM_EGR_UG;
  t->CNT = 0;
  t->CR1 |= TIM_CR1_CEN;
}

void encoder_init(void)
{
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_TIM2_CLK_ENABLE();
  __HAL_RCC_TIM3_CLK_ENABLE();

  GPIO_InitTypeDef g = {0};
  g.Mode = GPIO_MODE_AF_PP;
  g.Pull = GPIO_PULLUP;                 /* unplugged sensor = steady HIGH = no counts */
  g.Speed = GPIO_SPEED_FREQ_LOW;
  g.Pin = GPIO_PIN_0;
  g.Alternate = GPIO_AF1_TIM2;
  HAL_GPIO_Init(GPIOA, &g);
  g.Pin = GPIO_PIN_6;
  g.Alternate = GPIO_AF2_TIM3;
  HAL_GPIO_Init(GPIOA, &g);

  pulse_timer(TIM2, 0xFFFFFFFFu);
  pulse_timer(TIM3, 0xFFFFu);
  last_l = TIM2->CNT;
  last_r = (uint16_t)TIM3->CNT;
}

void encoder_read(int32_t *dl, int32_t *dr)  /* unsigned edge counts; control.c adds the sign */
{
  uint32_t l = TIM2->CNT;
  uint16_t r = (uint16_t)TIM3->CNT;
  *dl = (int32_t)(l - last_l);
  *dr = (int32_t)(uint16_t)(r - last_r);
  last_l = l;
  last_r = r;
}

#else /* quadrature encoders, or nothing */

static TIM_HandleTypeDef htim2, htim3;

static void enc_timer(TIM_HandleTypeDef *h, TIM_TypeDef *inst, uint32_t period)
{
  h->Instance = inst;
  h->Init.Prescaler = 0;
  h->Init.CounterMode = TIM_COUNTERMODE_UP;
  h->Init.Period = period;
  h->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  h->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

  TIM_Encoder_InitTypeDef e = {0};
  e.EncoderMode = TIM_ENCODERMODE_TI12;        /* x4 decoding */
  e.IC1Polarity = TIM_ICPOLARITY_RISING;
  e.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  e.IC1Prescaler = TIM_ICPSC_DIV1;
  e.IC1Filter = 6;                              /* reject short glitches */
  e.IC2Polarity = TIM_ICPOLARITY_RISING;
  e.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  e.IC2Prescaler = TIM_ICPSC_DIV1;
  e.IC2Filter = 6;
  HAL_TIM_Encoder_Init(h, &e);
  HAL_TIM_Encoder_Start(h, TIM_CHANNEL_ALL);
}


void encoder_init(void)
{
#if !USE_ENCODERS
  return;                               /* pins PA0/PA1/PA6/PA7 left free */
#endif
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_TIM2_CLK_ENABLE();
  __HAL_RCC_TIM3_CLK_ENABLE();

  GPIO_InitTypeDef g = {0};
  g.Mode = GPIO_MODE_AF_PP;
  g.Pull = GPIO_PULLUP;                 /* most hall/optical encoders are open-collector */
  g.Speed = GPIO_SPEED_FREQ_LOW;
  g.Pin = GPIO_PIN_0 | GPIO_PIN_1;
  g.Alternate = GPIO_AF1_TIM2;
  HAL_GPIO_Init(GPIOA, &g);
  g.Pin = GPIO_PIN_6 | GPIO_PIN_7;
  g.Alternate = GPIO_AF2_TIM3;
  HAL_GPIO_Init(GPIOA, &g);

  enc_timer(&htim2, TIM2, 0xFFFFFFFFu);
  enc_timer(&htim3, TIM3, 0xFFFFu);
  last_l = TIM2->CNT;
  last_r = (uint16_t)TIM3->CNT;
}

void encoder_read(int32_t *dl, int32_t *dr)
{
#if !USE_ENCODERS
  *dl = *dr = 0;
  return;
#endif
  uint32_t l = TIM2->CNT;
  uint16_t r = (uint16_t)TIM3->CNT;
  int32_t a = (int32_t)(l - last_l);           /* wrap-safe */
  int32_t b = (int16_t)(uint16_t)(r - last_r);  /* wrap-safe for <32k ticks per loop */
  last_l = l;
  last_r = r;
  *dl = ENCODER_LEFT_INVERT  ? -a : a;
  *dr = ENCODER_RIGHT_INVERT ? -b : b;
}

#endif /* USE_SPEED_SENSORS */
