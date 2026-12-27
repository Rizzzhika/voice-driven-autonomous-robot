#include "app.h"

/* PC10: external E-stop to GND (see ESTOP_EXTERNAL_NC in config.h). PC13: blue button (LOW = pressed).
 * Both raise an EXTI interrupt so the motors cut immediately, and are also polled
 * every control cycle in case an edge is missed.
 *
 * Noise filter: a running motor induces spikes of a few microseconds on the button wires,
 * which pulled PC10 low and latched a stop on their own. A real press holds the pin for
 * milliseconds, so an input only counts as pressed if it reads active on every sample of a
 * short quick check (~10 us) AND on nearly all samples of a ~200 us window. A press still
 * stops the motors within ~0.2 ms. */

#define FILTER_QUICK_SAMPLES 8          /* ~10 us: rejects most spikes cheaply */
#define FILTER_SAMPLES       64         /* over FILTER_WINDOW_US */
#define FILTER_WINDOW_US     200U
#define FILTER_MIN_ACTIVE    60         /* of FILTER_SAMPLES */

void estop_init(void)
{
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_SYSCFG_CLK_ENABLE();

  GPIO_InitTypeDef g = {0};
#if ESTOP_EXTERNAL_ENABLED
  g.Pin = GPIO_PIN_10;
  g.Mode = ESTOP_EXTERNAL_NC ? GPIO_MODE_IT_RISING : GPIO_MODE_IT_FALLING;
  g.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &g);
#endif
#if ESTOP_USER_BUTTON
  g.Pin = GPIO_PIN_13;
  g.Mode = GPIO_MODE_IT_FALLING;
  g.Pull = GPIO_NOPULL;                 /* board has an external pull-up */
  HAL_GPIO_Init(GPIOC, &g);
#endif
  /* cycle counter for the filter's timing */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);   /* highest priority */
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
}

/* one raw read: true if any stop input is at its active level right now */
static bool raw_active(void)
{
#if ESTOP_EXTERNAL_ENABLED
  if (((GPIOC->IDR & GPIO_PIN_10) != 0) == (ESTOP_EXTERNAL_NC != 0)) return true;
#endif
#if ESTOP_USER_BUTTON
  if ((GPIOC->IDR & GPIO_PIN_13) == 0) return true;
#endif
  return false;
}

bool estop_pin_active(void)
{
  for (int i = 0; i < FILTER_QUICK_SAMPLES; i++) {
    if (!raw_active()) return false;            /* a spike: gone within ~10 us */
  }
  const uint32_t step = (SystemCoreClock / 1000000U) * FILTER_WINDOW_US / FILTER_SAMPLES;
  int active = 0;
  uint32_t t = DWT->CYCCNT;
  for (int i = 0; i < FILTER_SAMPLES; i++) {
    while ((uint32_t)(DWT->CYCCNT - t) < step) { }
    t += step;
    if (raw_active()) active++;
  }
  return active >= FILTER_MIN_ACTIVE;
}

void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
  (void)pin;
  if (estop_pin_active()) control_estop();
}
