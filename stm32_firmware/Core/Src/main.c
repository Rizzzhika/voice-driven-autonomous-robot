/* Inspection robot - STM32 real-time motor controller (NUCLEO-F303RE)
 * Receives wheel speed commands from the Raspberry Pi, runs a 100 Hz PID loop,
 * reports encoder ticks back, and enforces E-stop + command timeout. */
#include "app.h"

uint8_t g_boot_flags;
static IWDG_HandleTypeDef hiwdg;

static void led_init(void)
{
  __HAL_RCC_GPIOA_CLK_ENABLE();
  GPIO_InitTypeDef g = {0};
  g.Pin = GPIO_PIN_5;               /* LD2 green LED */
  g.Mode = GPIO_MODE_OUTPUT_PP;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &g);
}

/* LED: fast blink = E-stop, slow blink = no commands from Pi, double blink = obstacle, solid = driving */
static void led_update(void)
{
  uint32_t t = HAL_GetTick();
  GPIO_PinState on;
  if (g_ctrl.estop_latched)    on = (t / 100) % 2 ? GPIO_PIN_SET : GPIO_PIN_RESET;
  else if (g_ctrl.obstacle)    on = (t % 1000) < 100 || ((t % 1000) > 200 && (t % 1000) < 300) ? GPIO_PIN_SET : GPIO_PIN_RESET;
  else if (g_ctrl.cmd_timeout) on = (t / 500) % 2 ? GPIO_PIN_SET : GPIO_PIN_RESET;
  else                         on = GPIO_PIN_SET;
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, on);
}

int main(void)
{
  HAL_Init();
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST)) g_boot_flags |= FLAG_WDG_RESET;
  __HAL_RCC_CLEAR_RESET_FLAGS();
  if (!clock_init()) g_boot_flags |= FLAG_HSE_FAIL;
#if !USE_ENCODERS
  g_boot_flags |= FLAG_OPEN_LOOP;
#endif

  motor_init();          /* first, so motor pins are driven LOW asap */
  encoder_init();
  estop_init();
  ultrasonic_init();
  control_init();
  link_init();
  led_init();
  control_timer_init();

  __HAL_DBGMCU_FREEZE_IWDG();           /* don't reset while halted in a debugger */
  hiwdg.Instance = IWDG;
  hiwdg.Init.Prescaler = IWDG_PRESCALER_32;   /* ~40 kHz LSI / 32 */
  hiwdg.Init.Reload = 625;                    /* ~500 ms */
  hiwdg.Init.Window = IWDG_WINDOW_DISABLE;
  HAL_IWDG_Init(&hiwdg);

  uint32_t last_loops = 0;
  while (1) {
    link_poll();
    ultrasonic_poll();
    if (g_state_tx_pending) {
      g_state_tx_pending = false;
      link_send_state();
    }
    /* only feed the dog while the control loop is actually running */
    if (g_ctrl.loop_count != last_loops) {
      last_loops = g_ctrl.loop_count;
      HAL_IWDG_Refresh(&hiwdg);
    }
    led_update();
  }
}
