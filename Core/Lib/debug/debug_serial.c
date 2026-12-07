#include "debug_serial.h"
#include "main.h"
#include "motor.h"
#include "uart.h"
#include "key.h"
#include "grayscale.h"
#include "icm45686.h"
#include <stdlib.h>
#include <string.h>

/* 仅采样编码器；尚未运行 PID。遥测 20 Hz，编码器快照 2 kHz。 */
extern TIM_HandleTypeDef htim1;
static volatile uint8_t g_sampling_ready;
static volatile int32_t g_delta[2];
static uint16_t g_previous[2];
static char g_tx[224], g_command[48];
static uint16_t g_length, g_sent;
static uint8_t g_command_length, g_discard;
static uint32_t g_last_send;
static void append(char c) { g_tx[g_length++] = c; }
static void number(int32_t value)
{
  char digits[10];
  uint8_t n = 0U;
  uint32_t magnitude = value < 0 ? 0U - (uint32_t)value : (uint32_t)value;
  if (value < 0) { append('-'); }
  do { digits[n++] = (char)('0' + magnitude % 10U); magnitude /= 10U; } while (magnitude);
  while (n) { append(digits[--n]); }
}
static void field(int32_t value) { number(value); append(','); }
static void command(void)
{
  char *end, *args;
  long id, value;
  if (strcmp(g_command, "stop") == 0) { Motor_StopAll(); return; }
  if (strncmp(g_command, "motor ", 6U) != 0) { return; }
  args = &g_command[6];
  id = strtol(args, &end, 10);
  if (end == args || (*end != ' ' && *end != '\t')) { return; }
  args = end;
  value = strtol(args, &end, 10);
  if (end == args) { return; }
  while (*end == ' ' || *end == '\t') { end++; }
  if (*end || id < 1 || id > 2 || value < -1000 || value > 1000) { return; }
  (void)Motor_SetOutput((Motor_Id)(id - 1), (int16_t)value);
}
static void sample_encoder(void)
{
  for (uint8_t i = 0U; i < 2U; i++)
  {
    uint16_t now = 0U, difference;
    if (Motor_ReadEncoderCount((Motor_Id)i, &now) != MOTOR_OK) { continue; }
    difference = (uint16_t)(now - g_previous[i]);
    g_previous[i] = now;
    g_delta[i] = (difference < 32768U ? (int32_t)difference : (int32_t)difference - 65536) *
        Motor_GetBinding((Motor_Id)i)->encoder_sign;
  }
}
/* 生成的 TIM1_UP_IRQHandler 经 HAL 分发到这里；HAL 已清除更新标志。 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim == &htim1 && g_sampling_ready)
  {
    sample_encoder();
  }
}
void DebugSerial_Init(void)
{
  uint32_t clock = HAL_RCC_GetPCLK2Freq();
  if ((RCC->CFGR & RCC_CFGR_PPRE2) != 0U)
  {
    clock *= 2U;
  }
  g_sampling_ready = 0U;
  if (htim1.Instance != TIM1 || htim1.State != HAL_TIM_STATE_READY ||
      TIM1->PSC != 71U || TIM1->ARR != 499U || TIM1->RCR != 0U ||
      (TIM1->SMCR & TIM_SMCR_SMS) != 0U ||
      (TIM1->CR1 & (TIM_CR1_CMS | TIM_CR1_DIR)) != 0U ||
      clock != (TIM1->PSC + 1U) * (TIM1->ARR + 1U) * 2000U)
  {
    Error_Handler();
    return;
  }
  for (uint8_t i = 0U; i < 2U; i++)
  {
    if (Motor_ReadEncoderCount((Motor_Id)i, &g_previous[i]) != MOTOR_OK)
    {
      Error_Handler();
      return;
    }
    g_delta[i] = 0;
  }
  __HAL_TIM_SET_COUNTER(&htim1, 0U);
  __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);
  HAL_NVIC_ClearPendingIRQ(TIM1_UP_IRQn);
  g_last_send = HAL_GetTick();
  g_sampling_ready = 1U;
  if (HAL_TIM_Base_Start_IT(&htim1) != HAL_OK)
  {
    g_sampling_ready = 0U;
    Error_Handler();
  }
}
static void telemetry(void)
{
  Icm45686_Sample sample;
  int32_t delta[2];
  uint32_t saved = __get_PRIMASK();
  uint8_t gray;
  __disable_irq();
  delta[0] = g_delta[0]; delta[1] = g_delta[1];
  __set_PRIMASK(saved);
  append('f'); append('w'); append(':');
  for (uint8_t i = 0U; i < 2U; i++)
  {
    int16_t output = Motor_GetOutput((Motor_Id)i);
    field(delta[i]);
    field(Motor_GetDirection((Motor_Id)i));
    field(output < 0 ? -output : output);
    field(0); /* PID 目标占空比：PID 尚未实现。 */
  }
  gray = Grayscale_Read();
  /* 二进制文本按 bit7 到 bit0 输出；仍是一个 FireWater 数值通道。 */
  for (int bit = 7; bit >= 0; bit--) { append((char)('0' + ((gray >> bit) & 1U))); }
  append(',');
  if (Icm45686_GetLatest(&sample) == ICM45686_OK)
  {
    for (uint8_t i = 0U; i < 3U; i++) { field(sample.accel_raw[i]); }
    for (uint8_t i = 0U; i < 3U; i++)
    {
      number(sample.gyro_raw[i]);
      if (i != 2U) { append(','); }
    }
  }
  else
  {
    /* 无效读数使用 nan，避免伪装成真实零值；不改变通道数。 */
    const char *invalid = "nan,nan,nan,nan,nan,nan";
    while (*invalid) { append(*invalid++); }
  }
  append('\n');
}
void DebugSerial_Task(void)
{
  uint8_t byte;
  uint16_t written = 0U;
  for (uint8_t budget = 0U; budget < 32U && UART_Read(UART_P1, &byte, 1U) == 1U; budget++)
  {
    if (byte == '\r' || byte == '\n')
    {
      if (!g_discard && g_command_length)
      {
        g_command[g_command_length] = '\0'; command();
      }
      g_command_length = g_discard = 0U;
    }
    else if (!g_discard)
    {
      if (g_command_length + 1U >= sizeof(g_command)) { g_discard = 1U; }
      else { g_command[g_command_length++] = (char)byte; }
    }
  }
  if (g_sent == g_length)
  {
    Key_Event event;
    g_sent = g_length = 0U;
    if (Key_ReadEvent(&event))
    {
      if (event.type == KEY_EVENT_PRESSED)
      {
        const char *prefix = "key id=";
        const char *suffix = " pressed\n";
        while (*prefix) { append(*prefix++); }
        number(event.key + 1U);
        while (*suffix) { append(*suffix++); }
      }
    }
    if (!g_length && (uint32_t)(HAL_GetTick() - g_last_send) >= 50U)
    {
      g_last_send = HAL_GetTick(); telemetry();
    }
  }
  if (g_sent < g_length)
  {
    (void)UART_Send(UART_P1, (const uint8_t *)&g_tx[g_sent], g_length - g_sent, &written);
    g_sent += written;
  }
}
