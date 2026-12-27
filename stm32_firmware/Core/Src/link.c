/* Serial link to the Raspberry Pi over USART2 = the Nucleo's ST-LINK USB virtual COM port.
 *
 * Frame: 0xAA 0x55 <type> <len> <payload[len]> <crc8>
 *        crc8 = CRC-8 (poly 0x07, init 0) over type, len, payload. Little-endian fields.
 *
 * Pi -> STM32
 *   0x01 CMD_VEL         int16 left, int16 right       wheel speed in mrad/s
 *   0x02 CMD_PWM         int16 left, int16 right       open-loop duty, -1000..1000
 *   0x03 ESTOP_RESET     -                             clears latch if no stop input active
 *   0x04 SET_PID         float kp, float ki, float kf
 *   0x05 ESTOP           -                             software E-stop (e.g. voice "stop")
 *   0x06 PING            -                             replies with INFO
 * STM32 -> Pi
 *   0x81 STATE (50 Hz)   uint32 ms, int32 ticksL, int32 ticksR, int16 velL, int16 velR (mrad/s),
 *                        int16 dutyL, int16 dutyR (permille, what the motors really get),
 *                        uint8 flags, uint16 range_mm (0xFFFF unknown, 0xFFFE nothing in range)
 *   0x82 INFO            uint8 ver_major, uint8 ver_minor, uint16 control_hz, float cpr,
 *                        float kp, float ki, float kf, uint8 boot_flags
 */
#include "app.h"
#include <string.h>

#define FW_MAJOR 1
#define FW_MINOR 5
#define RX_BUF   256
#define MAX_PAYLOAD 32

static UART_HandleTypeDef huart2;
static DMA_HandleTypeDef hdma_rx, hdma_tx;
static uint8_t rx_buf[RX_BUF];
static uint16_t rx_tail;
static uint8_t tx_buf[64];

void link_init(void)
{
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_USART2_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  GPIO_InitTypeDef g = {0};
  g.Pin = GPIO_PIN_2 | GPIO_PIN_3;
  g.Mode = GPIO_MODE_AF_PP;
  g.Pull = GPIO_PULLUP;
  g.Speed = GPIO_SPEED_FREQ_HIGH;
  g.Alternate = GPIO_AF7_USART2;
  HAL_GPIO_Init(GPIOA, &g);

  hdma_rx.Instance = DMA1_Channel6;
  hdma_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
  hdma_rx.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_rx.Init.MemInc = DMA_MINC_ENABLE;
  hdma_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  hdma_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  hdma_rx.Init.Mode = DMA_CIRCULAR;
  hdma_rx.Init.Priority = DMA_PRIORITY_HIGH;
  HAL_DMA_Init(&hdma_rx);
  __HAL_LINKDMA(&huart2, hdmarx, hdma_rx);

  hdma_tx.Instance = DMA1_Channel7;
  hdma_tx.Init = hdma_rx.Init;
  hdma_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
  hdma_tx.Init.Mode = DMA_NORMAL;
  hdma_tx.Init.Priority = DMA_PRIORITY_LOW;
  HAL_DMA_Init(&hdma_tx);
  __HAL_LINKDMA(&huart2, hdmatx, hdma_tx);

  huart2.Instance = USART2;
  huart2.Init.BaudRate = LINK_BAUD;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_RXOVERRUNDISABLE_INIT;
  huart2.AdvancedInit.OverrunDisable = UART_ADVFEATURE_OVERRUN_DISABLE;
  HAL_UART_Init(&huart2);

  HAL_NVIC_SetPriority(DMA1_Channel6_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel6_IRQn);
  HAL_NVIC_SetPriority(DMA1_Channel7_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel7_IRQn);
  HAL_NVIC_SetPriority(USART2_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(USART2_IRQn);

  HAL_UART_Receive_DMA(&huart2, rx_buf, RX_BUF);
  rx_tail = 0;
}

void DMA1_Channel6_IRQHandler(void) { HAL_DMA_IRQHandler(&hdma_rx); }
void DMA1_Channel7_IRQHandler(void) { HAL_DMA_IRQHandler(&hdma_tx); }
void USART2_IRQHandler(void)        { HAL_UART_IRQHandler(&huart2); }

void HAL_UART_ErrorCallback(UART_HandleTypeDef *h)
{
  if (h == &huart2 && h->RxState == HAL_UART_STATE_READY) {
    HAL_UART_Receive_DMA(&huart2, rx_buf, RX_BUF);   /* restart after framing/noise error */
    rx_tail = 0;
  }
}

static uint8_t crc8(const uint8_t *p, uint16_t n)
{
  uint8_t c = 0;
  while (n--) {
    c ^= *p++;
    for (int i = 0; i < 8; i++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
  }
  return c;
}

static void send_frame(uint8_t type, const void *payload, uint8_t len)
{
  /* wait briefly for a previous DMA transfer (a 27-byte frame takes ~2.3 ms) */
  uint32_t t0 = HAL_GetTick();
  while (huart2.gState != HAL_UART_STATE_READY) {
    if (HAL_GetTick() - t0 > 5) return;
  }
  tx_buf[0] = 0xAA;
  tx_buf[1] = 0x55;
  tx_buf[2] = type;
  tx_buf[3] = len;
  memcpy(&tx_buf[4], payload, len);
  tx_buf[4 + len] = crc8(&tx_buf[2], (uint16_t)(len + 2));
  HAL_UART_Transmit_DMA(&huart2, tx_buf, (uint16_t)(len + 5));
}

static int16_t sat16(float v)
{
  return v > 32767.0f ? 32767 : (v < -32768.0f ? -32768 : (int16_t)v);
}

void link_send_state(void)
{
  uint8_t p[23];
  ctrl_state_t s;
  __disable_irq();
  s = g_ctrl;
  __enable_irq();

  uint32_t ms = HAL_GetTick();
  int16_t v[4] = { sat16(s.vel[0] * 1000.0f), sat16(s.vel[1] * 1000.0f),
                   sat16(s.duty[0] * 1000.0f), sat16(s.duty[1] * 1000.0f) };
  uint8_t flags = g_boot_flags;
  if (s.estop_latched)     flags |= FLAG_ESTOP_LATCHED;
  if (estop_pin_active())  flags |= FLAG_ESTOP_PIN;
  if (s.cmd_timeout)       flags |= FLAG_CMD_TIMEOUT;
  if (s.mode == MODE_PWM)  flags |= FLAG_MODE_PWM;
  if (s.obstacle)          flags |= FLAG_OBSTACLE;
  uint16_t range = ultrasonic_range_mm();

  memcpy(&p[0], &ms, 4);
  memcpy(&p[4], &s.ticks[0], 4);
  memcpy(&p[8], &s.ticks[1], 4);
  memcpy(&p[12], v, 8);
  p[20] = flags;
  memcpy(&p[21], &range, 2);
  send_frame(0x81, p, sizeof p);
}

static void send_info(void)
{
  uint8_t p[21];
  uint16_t hz = CONTROL_HZ;
  float cpr = ENCODER_CPR;
  p[0] = FW_MAJOR;
  p[1] = FW_MINOR;
  memcpy(&p[2], &hz, 2);
  memcpy(&p[4], &cpr, 4);
  memcpy(&p[8], &g_ctrl.kp, 4);
  memcpy(&p[12], &g_ctrl.ki, 4);
  memcpy(&p[16], &g_ctrl.kf, 4);
  p[20] = g_boot_flags;
  send_frame(0x82, p, sizeof p);
}

static void handle(uint8_t type, const uint8_t *p, uint8_t len)
{
  int16_t a, b;
  switch (type) {
  case 0x01:
    if (len != 4) return;
    memcpy(&a, p, 2); memcpy(&b, p + 2, 2);
    control_cmd_vel(a / 1000.0f, b / 1000.0f);
    break;
  case 0x02:
    if (len != 4) return;
    memcpy(&a, p, 2); memcpy(&b, p + 2, 2);
    control_cmd_pwm(a / 1000.0f, b / 1000.0f);
    break;
  case 0x03:
    control_estop_reset();
    break;
  case 0x04:
    if (len != 12) return;
    __disable_irq();
    memcpy(&g_ctrl.kp, p, 4);
    memcpy(&g_ctrl.ki, p + 4, 4);
    memcpy(&g_ctrl.kf, p + 8, 4);
    __enable_irq();
    send_info();
    break;
  case 0x05:
    control_estop();
    break;
  case 0x06:
    send_info();
    break;
  default:
    break;
  }
}

void link_poll(void)
{
  static enum { P_S1, P_S2, P_TYPE, P_LEN, P_DATA, P_CRC } st = P_S1;
  static uint8_t frame[2 + MAX_PAYLOAD];   /* type, len, payload */
  static uint8_t idx;

  uint16_t head = (uint16_t)(RX_BUF - __HAL_DMA_GET_COUNTER(huart2.hdmarx));
  while (rx_tail != head) {
    uint8_t c = rx_buf[rx_tail];
    rx_tail = (uint16_t)((rx_tail + 1) % RX_BUF);
    switch (st) {
    case P_S1:   st = (c == 0xAA) ? P_S2 : P_S1; break;
    case P_S2:   st = (c == 0x55) ? P_TYPE : (c == 0xAA ? P_S2 : P_S1); break;
    case P_TYPE: frame[0] = c; st = P_LEN; break;
    case P_LEN:
      if (c > MAX_PAYLOAD) { st = P_S1; break; }
      frame[1] = c; idx = 0;
      st = c ? P_DATA : P_CRC;
      break;
    case P_DATA:
      frame[2 + idx++] = c;
      if (idx == frame[1]) st = P_CRC;
      break;
    case P_CRC:
      if (crc8(frame, (uint16_t)(frame[1] + 2)) == c) handle(frame[0], &frame[2], frame[1]);
      st = P_S1;
      break;
    }
  }
}
