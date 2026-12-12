/* 异步 I2C 中断状态机 OLED 驱动：仅保留单页发送帧与紧凑文本缓冲，无全屏显存占用。 */
#include "oled.h"
#include "oled_config.h"
#include "oled_port.h"
#include "oled_font.h"
#include <stddef.h>
#include <string.h>

enum
{
  JOB_NONE = 0,
  JOB_INIT,
  JOB_FILL,
  JOB_FOUR_LINES,
  JOB_TEXT,
  JOB_RAW
};

enum
{
  PHASE_DELAY = 0,
  PHASE_POSITION,
  PHASE_DATA,
  PHASE_ON,
  PHASE_RAW,
  PHASE_FINISH
};

static const uint8_t g_init_commands[] =
{
  0xAE, 0x20, 0x02, 0xB0, (OLED_ROTATE_180 ? 0xC0 : 0xC8), 0x00, 0x10, 0x40,
  0x81, 0xFF, (OLED_ROTATE_180 ? 0xA0 : 0xA1), 0xA6, 0xA8, 0x3F, 0xA4, 0xD3,
  0x00, 0xD5, 0xF0, 0xD9, 0x22, 0xDA, 0x12, 0xDB,
  0x20, 0x8D, 0x14
};

static uint8_t g_frame[OLED_WIDTH + 1U];
/* 四行模式复用 4×16=64 字节；单行模式复用前 21 字节 */
static char g_text[64];
static uint32_t g_delay_start;
static int8_t g_error;
static uint8_t g_job;
static uint8_t g_phase;
static uint8_t g_waiting;
static uint8_t g_retrying;
static uint8_t g_ready;
static uint8_t g_page;
static uint8_t g_page_end;
static uint8_t g_x;
static uint8_t g_size;
static uint8_t g_text_length;
static uint8_t g_fill;

static OLED_Result reject(OLED_Result error)
{
  g_error = (int8_t)error;
  return error;
}

static OLED_Result available(bool initialization)
{
  OLED_Result result;
  if (g_job != JOB_NONE)
  {
    return reject(OLED_ERR_BUSY);
  }
  result = initialization ? OLEDPort_Init() :
      (OLEDPort_IsForeground() ? OLED_OK : OLED_ERR_CONTEXT);
  if (result != OLED_OK)
  {
    return reject(result);
  }
  if (!initialization && !g_ready)
  {
    return reject(OLED_ERR_NOT_READY);
  }
  return OLED_OK;
}

static void finish(OLED_Result result)
{
  if (g_job == JOB_INIT && result == OLED_OK)
  {
    g_ready = 1U;
  }
  else if (result != OLED_OK)
  {
    g_ready = 0U;
  }
  g_job = JOB_NONE;
  g_waiting = g_retrying = 0U;
  g_error = (int8_t)result;
}

static bool send(uint16_t length, uint8_t next_phase)
{
  OLED_Result result = OLEDPort_Start(g_frame, length);
  if (result == OLED_ERR_BUSY)
  {
    /* 暂时 BUSY 不销毁显示任务；复用上电时间戳限制重试时长。 */
    if (!g_retrying)
    {
      g_delay_start = OLEDPort_Now();
      g_retrying = 1U;
    }
    else if ((uint32_t)(OLEDPort_Now() - g_delay_start) >= OLED_TRANSFER_TIMEOUT_MS)
    {
      finish(OLED_ERR_TIMEOUT);
    }
    return false;
  }
  if (result != OLED_OK)
  {
    finish(result);
    return false;
  }
  g_retrying = 0U;
  g_waiting = 1U;
  g_phase = next_phase;
  return true;
}

static void render_page(void)
{
  uint8_t *dst = &g_frame[1];

  g_frame[0] = 0x40U;
  if (g_job == JOB_FILL || g_job == JOB_INIT)
  {
    memset(dst, g_job == JOB_INIT ? 0U : g_fill, OLED_WIDTH);
    return;
  }

  if (g_job == JOB_FOUR_LINES || g_size == 2U)
  {
    uint8_t count = (g_job == JOB_FOUR_LINES) ? 16U : g_text_length;
    const char *text = (g_job == JOB_FOUR_LINES) ? &g_text[(g_page >> 1) * 16U] : g_text;
    uint16_t half_offset = (uint16_t)((g_page & 1U) * 8U);

    for (uint8_t i = 0U; i < count; i++, dst += 8)
    {
      uint8_t ch = (uint8_t)text[i];
      uint8_t idx = (ch >= ' ' && ch <= '~') ? (uint8_t)(ch - ' ') : 0U;
      memcpy(dst, &F8X16[(uint16_t)idx * 16U + half_offset], 8U);
    }
  }
  else
  {
    for (uint8_t i = 0U; i < g_text_length; i++, dst += 6)
    {
      uint8_t ch = (uint8_t)g_text[i];
      uint8_t idx = (ch >= ' ' && ch <= 'z') ? (uint8_t)(ch - ' ') : 0U;
      memcpy(dst, F6x8[idx], 6U);
    }
  }
}

OLED_Result OLED_Init(void)
{
  OLED_Result result = available(true);
  if (result != OLED_OK)
  {
    return result;
  }
  g_ready = 0U;
  g_job = JOB_INIT;
  g_phase = PHASE_DELAY;
  g_page = 0U;
  g_page_end = 8U;
  g_x = 0U;
  g_error = (int8_t)OLED_OK;
  g_delay_start = OLEDPort_Now();
  return OLED_OK;
}

void OLED_Task(void)
{
  if (g_job == JOB_NONE || !OLEDPort_IsForeground())
  {
    return;
  }
  if (g_waiting)
  {
    OLED_Result result = OLEDPort_Poll();
    if (result == OLED_PENDING)
    {
      return;
    }
    if (result != OLED_OK)
    {
      finish(result);
      return;
    }
    g_waiting = 0U;
  }

  switch (g_phase)
  {
    case PHASE_DELAY:
      if (!g_retrying)
      {
        if ((uint32_t)(OLEDPort_Now() - g_delay_start) < OLED_POWER_ON_DELAY_MS)
        {
          return;
        }
        g_frame[0] = 0x00U;
        memcpy(&g_frame[1], g_init_commands, sizeof(g_init_commands));
      }
      send((uint16_t)(sizeof(g_init_commands) + 1U), PHASE_POSITION);
      break;

    case PHASE_POSITION:
      if (!g_retrying)
      {
        uint8_t x = (uint8_t)(g_x + OLED_COLUMN_OFFSET);
        g_frame[0] = 0x00U;
        g_frame[1] = (uint8_t)(0xB0U + g_page);
        g_frame[2] = (uint8_t)(x & 0x0FU);
        g_frame[3] = (uint8_t)(0x10U | (x >> 4));
      }
      send(4U, PHASE_DATA);
      break;

    case PHASE_DATA:
    {
      uint16_t length = (g_job == JOB_TEXT) ?
          (uint16_t)(g_text_length * (g_size == 2U ? 8U : 6U)) : OLED_WIDTH;
      uint8_t next;
      if (!g_retrying)
      {
        render_page();
      }
      next = (g_page + 1U < g_page_end) ? PHASE_POSITION :
          (g_job == JOB_INIT ? PHASE_ON : PHASE_FINISH);
      if (send((uint16_t)(length + 1U), next))
      {
        g_page++;
      }
      break;
    }

    case PHASE_ON:
      if (!g_retrying)
      {
        g_frame[0] = 0x00U;
        g_frame[1] = 0xAFU;
      }
      send(2U, PHASE_FINISH);
      break;

    case PHASE_RAW:
      send(g_text_length, PHASE_FINISH);
      break;

    default:
      finish(OLED_OK);
      break;
  }
}

bool OLED_IsBusy(void)
{
  return g_job != JOB_NONE;
}

bool OLED_IsReady(void)
{
  return g_ready != 0U;
}

OLED_Result OLED_GetLastError(void)
{
  return (OLED_Result)g_error;
}

OLED_Result OLED_Fill(uint8_t data)
{
  OLED_Result result = available(false);
  if (result != OLED_OK)
  {
    return result;
  }
  g_job = JOB_FILL;
  g_phase = PHASE_POSITION;
  g_page = 0U;
  g_page_end = 8U;
  g_x = 0U;
  g_fill = data;
  g_error = (int8_t)OLED_OK;
  return OLED_OK;
}

OLED_Result OLED_CLS(void)
{
  return OLED_Fill(0U);
}

static OLED_Result raw_cmd_request(const uint8_t *cmd, uint8_t length)
{
  OLED_Result result = available(false);
  if (result != OLED_OK)
  {
    return result;
  }
  g_frame[0] = 0x00U;
  memcpy(&g_frame[1], cmd, length);
  g_job = JOB_RAW;
  g_error = (int8_t)OLED_OK;
  g_text_length = (uint8_t)(length + 1U);
  g_phase = PHASE_RAW;
  return OLED_OK;
}

OLED_Result OLED_ON(void)
{
  static const uint8_t cmd[] = {0x8D, 0x14, 0xAF};
  return raw_cmd_request(cmd, sizeof(cmd));
}

OLED_Result OLED_OFF(void)
{
  static const uint8_t cmd[] = {0xAE, 0x8D, 0x10};
  return raw_cmd_request(cmd, sizeof(cmd));
}

OLED_Result OLED_ShowString(uint8_t line, uint8_t column, const char *text, uint8_t size)
{
  uint8_t width = (size == 2U) ? 8U : 6U;
  uint8_t columns = (uint8_t)(OLED_WIDTH / width);
  uint8_t rows = (size == 2U) ? 4U : 8U;
  uint8_t max_chars, count = 0U;
  OLED_Result result;

  if ((size != 1U && size != 2U) || line == 0U || line > rows ||
      column == 0U || column > columns || text == NULL)
  {
    return reject(OLED_ERR_PARAM);
  }
  result = available(false);
  if (result != OLED_OK)
  {
    return result;
  }

  max_chars = (uint8_t)(columns - column + 1U);
  while (count < max_chars && text[count] != '\0')
  {
    g_text[count] = text[count];
    count++;
  }
  g_error = (int8_t)OLED_OK;
  if (count == 0U)
  {
    return OLED_OK;
  }

  g_size = size;
  g_text_length = count;
  g_x = (uint8_t)((column - 1U) * width);
  g_page = (uint8_t)((line - 1U) * (size == 2U ? 2U : 1U));
  g_page_end = (uint8_t)(g_page + (size == 2U ? 2U : 1U));
  g_job = JOB_TEXT;
  g_phase = PHASE_POSITION;
  return OLED_OK;
}

OLED_Result OLED_ShowChar(uint8_t line, uint8_t column, char ch, uint8_t size)
{
  const char text[2] = {ch, '\0'};
  return OLED_ShowString(line, column, text, size);
}

OLED_Result OLED_ShowFourLines(const char *a, const char *b, const char *c, const char *d)
{
  const char *const lines[4] = {a, b, c, d};
  OLED_Result result = available(false);
  if (result != OLED_OK)
  {
    return result;
  }

  memset(g_text, ' ', sizeof(g_text));
  for (uint8_t row = 0U; row < 4U; row++)
  {
    const char *src = lines[row];
    char *dst = &g_text[row * 16U];
    if (src != NULL)
    {
      for (uint8_t i = 0U; i < 16U && src[i] != '\0'; i++)
      {
        dst[i] = src[i];
      }
    }
  }
  g_job = JOB_FOUR_LINES;
  g_phase = PHASE_POSITION;
  g_page = 0U;
  g_page_end = 8U;
  g_x = 0U;
  g_error = (int8_t)OLED_OK;
  return OLED_OK;
}

static void format_unsigned(char *text, uint32_t number, uint8_t length, uint8_t base)
{
  text[length] = '\0';
  while (length != 0U)
  {
    uint8_t digit = (uint8_t)(number % base);
    text[--length] = (char)(digit < 10U ? '0' + digit : 'A' + digit - 10);
    number /= base;
  }
}

OLED_Result OLED_ShowNum(uint8_t line, uint8_t column, uint32_t number, uint8_t length, uint8_t size)
{
  char text[11];
  if (length == 0U || length > 10U)
  {
    return reject(OLED_ERR_PARAM);
  }
  format_unsigned(text, number, length, 10U);
  return OLED_ShowString(line, column, text, size);
}

OLED_Result OLED_ShowSignedNum(uint8_t line, uint8_t column, int32_t number, uint8_t length, uint8_t size)
{
  char text[12];
  uint32_t magnitude = (number < 0) ? (0U - (uint32_t)number) : (uint32_t)number;
  if (length == 0U || length > 10U)
  {
    return reject(OLED_ERR_PARAM);
  }
  text[0] = (number < 0) ? '-' : '+';
  format_unsigned(&text[1], magnitude, length, 10U);
  return OLED_ShowString(line, column, text, size);
}

OLED_Result OLED_ShowHexNum(uint8_t line, uint8_t column, uint32_t number, uint8_t length, uint8_t size)
{
  char text[9];
  if (length == 0U || length > 8U)
  {
    return reject(OLED_ERR_PARAM);
  }
  format_unsigned(text, number, length, 16U);
  return OLED_ShowString(line, column, text, size);
}

OLED_Result OLED_ShowBinNum(uint8_t line, uint8_t column, uint32_t number, uint8_t length, uint8_t size)
{
  char text[22];
  if (length == 0U || length > 21U)
  {
    return reject(OLED_ERR_PARAM);
  }
  format_unsigned(text, number, length, 2U);
  return OLED_ShowString(line, column, text, size);
}
