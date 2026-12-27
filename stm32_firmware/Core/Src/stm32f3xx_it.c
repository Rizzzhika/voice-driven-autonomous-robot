#include "app.h"

void SysTick_Handler(void) { HAL_IncTick(); }
void EXTI15_10_IRQHandler(void)
{
  HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_10);
  HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_13);
}

void NMI_Handler(void) { }

/* On any fault: kill PWM outputs at register level, then hang until the watchdog resets us. */
static void fault_stop(void)
{
  TIM1->BDTR &= ~TIM_BDTR_MOE;
  GPIOB->BSRR = (GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2) << 16;
  GPIOC->BSRR = (GPIO_PIN_0 | GPIO_PIN_1) << 16;
  while (1) { }
}
void HardFault_Handler(void)  { fault_stop(); }
void MemManage_Handler(void)  { fault_stop(); }
void BusFault_Handler(void)   { fault_stop(); }
void UsageFault_Handler(void) { fault_stop(); }
void SVC_Handler(void) { }
void DebugMon_Handler(void) { }
void PendSV_Handler(void) { }
