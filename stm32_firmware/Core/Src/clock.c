#include "app.h"

/* 72 MHz SYSCLK. The Nucleo's ST-LINK feeds an 8 MHz clock into PF0 (HSE bypass).
 * If that's missing (solder bridges changed), fall back to the internal 8 MHz HSI,
 * which on the F303xE can also reach 72 MHz via PREDIV/1 x9. */
static bool pll_config(uint32_t src)
{
  RCC_OscInitTypeDef osc = {0};
  if (src == RCC_PLLSOURCE_HSE) {
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState = RCC_HSE_BYPASS;
  } else {
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    osc.HSIState = RCC_HSI_ON;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  }
  osc.PLL.PLLState  = RCC_PLL_ON;
  osc.PLL.PLLSource = src;
  osc.PLL.PREDIV    = RCC_PREDIV_DIV1;
  osc.PLL.PLLMUL    = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&osc) != HAL_OK) return false;

  RCC_ClkInitTypeDef clk = {0};
  clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                  RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
  clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
  clk.APB1CLKDivider = RCC_HCLK_DIV2;   /* 36 MHz max; APB1 timers run at 72 MHz */
  clk.APB2CLKDivider = RCC_HCLK_DIV1;
  return HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) == HAL_OK;
}

bool clock_init(void)
{
  if (pll_config(RCC_PLLSOURCE_HSE)) return true;
  if (!pll_config(RCC_PLLSOURCE_HSI)) {
    while (1) { }   /* no clock at all: let the watchdog / user reset */
  }
  return false;
}
