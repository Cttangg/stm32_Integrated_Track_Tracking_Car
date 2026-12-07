#include "debug_serial.h"
#include "main.h"
#include "motor.h"
#include "uart.h"
#include "key.h"
#include "grayscale.h"
#include "icm45686.h"
#include <stdlib.h>
#include <string.h>

/* 串口调试指令与 20 Hz FireWater 遥测（编码器由 motor 模块在 TIM1 1ms 中断统一采样滤波）。 */
static char g_tx[240];
static char g_command[48];
static uint16_t g_length;
static uint16_t g_sent;
static uint8_t g_command_length;
static uint8_t g_discard;
static uint32_t g_last_send;

static void append(char c)
{
  g_tx[g_length++] = c;
}

static void append_str(const char *s)
{
  while (*s != '\0')
  {
    append(*s++);
  }
}

static void number(int32_t value)
{
  char digits[10];
  uint8_t n = 0U;
  uint32_t magnitude = (value < 0) ? (0U - (uint32_t)value) : (uint32_t)value;

  if (value < 0)
  {
    append('-');
  }
  do
  {
    digits[n++] = (char)('0' + (magnitude % 10U));
    magnitude /= 10U;
  } while (magnitude != 0U);

  while (n != 0U)
  {
    append(digits[--n]);
  }
}

static void field(int32_t value)
{
  number(value);
  append(',');
}

/* 将放大 1000 倍的定点速度格式化为保留 2 位小数的数值字段（零值直接输出 0，避免 -0.00） */
static void field_milli_2dp(int32_t milli)
{
  uint32_t abs_milli = (milli < 0) ? (0U - (uint32_t)milli) : (uint32_t)milli;
  uint32_t centi = (abs_milli + 5U) / 10U;

  if (centi == 0U)
  {
    append('0');
    append(',');
    return;
  }
  if (milli < 0)
  {
    append('-');
  }
  number((int32_t)(centi / 100U));
  append('.');
  append((char)('0' + ((centi / 10U) % 10U)));
  append((char)('0' + (centi % 10U)));
  append(',');
}

static const char *skip_spaces(const char *s)
{
  while (*s == ' ' || *s == '\t')
  {
    s++;
  }
  return s;
}

static void command(void)
{
  const char *cmd = skip_spaces(g_command);
  const char *args;
  char *end;
  long id, value;

  if (strncmp(cmd, "stop", 4U) == 0 && *skip_spaces(cmd + 4) == '\0')
  {
    Motor_StopAll();
    return;
  }

  if (strncmp(cmd, "motor", 5U) != 0 || (cmd[5] != ' ' && cmd[5] != '\t'))
  {
    return;
  }

  args = skip_spaces(cmd + 5);
  id = strtol(args, &end, 10);
  if (end == args || (*end != ' ' && *end != '\t'))
  {
    return;
  }

  args = skip_spaces(end);
  value = strtol(args, &end, 10);
  if (end == args || *skip_spaces(end) != '\0')
  {
    return;
  }

  if (id < 1 || id > 2 || value < -1000 || value > 1000)
  {
    return;
  }
  (void)Motor_SetOutput((Motor_Id)(id - 1), (int16_t)value);
}

void DebugSerial_Init(void)
{
  g_length = 0U;
  g_sent = 0U;
  g_command_length = 0U;
  g_discard = 0U;
  g_last_send = HAL_GetTick();
}

static void telemetry(void)
{
  Icm45686_Sample sample;
  uint8_t gray;

  append('f');
  append('w');
  append(':');

  for (uint8_t i = 0U; i < 2U; i++)
  {
    Motor_EncoderSample enc = {0};
    int16_t output = Motor_GetOutput((Motor_Id)i);

    (void)Motor_GetEncoderSample((Motor_Id)i, &enc);
    field_milli_2dp(enc.speed_filt_milli);
    field(Motor_GetDirection((Motor_Id)i));
    field(output < 0 ? -output : output);
    field(0); /* PID 目标速度：PID 尚未实现 */
  }

  gray = Grayscale_Read();
  /* 二进制文本按 bit7 到 bit0 输出；仍是一个 FireWater 数值通道。 */
  for (int bit = 7; bit >= 0; bit--) { append((char)('0' + ((gray >> bit) & 1U))); }
  append(',');

  if (Icm45686_GetLatest(&sample) == ICM45686_OK)
  {
    for (uint8_t i = 0U; i < 3U; i++)
    {
      field(sample.accel_raw[i]);
    }
    for (uint8_t i = 0U; i < 3U; i++)
    {
      number(sample.gyro_raw[i]);
      if (i != 2U)
      {
        append(',');
      }
    }
  }
  else
  {
    /* 无效读数使用 nan，避免伪装成真实零值；不改变通道数。 */
    append_str("nan,nan,nan,nan,nan,nan");
  }
  append('\n');
}

void DebugSerial_Task(void)
{
  static const char *const k_key_names[KEY_COUNT] = {"[I]", "[II]", "[III]", "[IV]"};
  uint8_t byte;
  uint16_t written = 0U;

  for (uint8_t budget = 0U; budget < 32U && UART_Read(UART_P1, &byte, 1U) == 1U; budget++)
  {
    if (byte == '\r' || byte == '\n')
    {
      if (!g_discard && g_command_length != 0U)
      {
        g_command[g_command_length] = '\0';
        command();
      }
      g_command_length = 0U;
      g_discard = 0U;
    }
    else if (!g_discard)
    {
      if (g_command_length + 1U >= sizeof(g_command))
      {
        g_discard = 1U;
      }
      else
      {
        g_command[g_command_length++] = (char)byte;
      }
    }
  }

  if (g_sent == g_length)
  {
    Key_Event event;
    uint32_t now = HAL_GetTick();
    g_sent = 0U;
    g_length = 0U;

    if (Key_ReadEvent(&event) && event.type == KEY_EVENT_PRESSED && event.key < KEY_COUNT)
    {
      /* 使用罗马序号避免包含阿拉伯数字，防止 VOFA+ FireWater 将日志行误解析为单通道采样毛刺 */
      append_str("key ");
      append_str(k_key_names[event.key]);
      append_str(" pressed\n");
    }

    if (g_length == 0U && (uint32_t)(now - g_last_send) >= 50U)
    {
      g_last_send = now;
      telemetry();
    }
  }

  if (g_sent < g_length)
  {
    (void)UART_Send(UART_P1, (const uint8_t *)&g_tx[g_sent], (uint16_t)(g_length - g_sent), &written);
    g_sent = (uint16_t)(g_sent + written);
  }
}
