/* 参考 TI ttc_integrated_ver 的 OLED 命令、ASCII 字库和分页显示方式。
 * 本实现采用异步 I2C 中断状态机；图形帧仅保留当前页，原库 BMP1 不迁移。
 */
#include "oled.h"
#include "oled_config.h"
#include "oled_port.h"
#include "oled_font.h"
#include <stddef.h>
#include <string.h>

typedef enum
{
  JOB_NONE, JOB_INIT, JOB_FILL, JOB_FOUR_LINES, JOB_TEXT, JOB_RAW
} Job;
typedef enum
{
  PHASE_DELAY, PHASE_POSITION, PHASE_DATA, PHASE_ON, PHASE_FINISH
} Phase;

static const uint8_t g_init_commands[] =
{
  0xAE, 0x20, 0x02, 0xB0, 0xC8, 0x00, 0x10, 0x40,
  0x81, 0xFF, 0xA1, 0xA6, 0xA8, 0x3F, 0xA4, 0xD3,
  0x00, 0xD5, 0xF0, 0xD9, 0x22, 0xDA, 0x12, 0xDB,
  0x20, 0x8D, 0x14
};

static uint8_t g_frame[OLED_WIDTH + 1U];
static char g_text[4][22];
static Job g_job;
static Phase g_phase;
static bool g_waiting, g_ready;
static uint8_t g_page, g_page_end, g_x, g_size, g_text_length, g_fill;
static uint32_t g_delay_start;
static OLED_Result g_error;

static OLED_Result reject(OLED_Result error)
{
  g_error = error;
  return error;
}

static OLED_Result available(bool initialization)
{
  OLED_Result result;
  if (g_job != JOB_NONE)
  {
    return reject(OLED_ERR_BUSY);
  }
  result = OLEDPort_Init();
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
    g_ready = true;
  }
  if (result != OLED_OK)
  {
    g_ready = false;
  }
  g_job = JOB_NONE;
  g_waiting = false;
  g_error = result;
}

static void send(uint16_t length, Phase next)
{
  OLED_Result result = OLEDPort_Start(g_frame, length);
  if (result != OLED_OK)
  {
    finish(result); return;
  }
  g_waiting = true;
  g_phase = next;
}

static uint8_t character_index(char ch, uint8_t size)
{
  uint8_t value = (uint8_t)ch;
  uint8_t last = size == 2U ? (uint8_t)'~' : (uint8_t)'z';
  return value >= ' ' && value <= last ? (uint8_t)(value - ' ') : 0U;
}

static void render_page(void)
{
  g_frame[0] = 0x40U;
  if (g_job == JOB_FILL || g_job == JOB_INIT)
  {
    memset(&g_frame[1], g_job == JOB_INIT ? 0U : g_fill, OLED_WIDTH);
  }
  else
  {
    uint8_t size = g_job == JOB_FOUR_LINES ? 2U : g_size;
    uint8_t width = size == 2U ? 8U : 6U;
    uint8_t count = g_job == JOB_FOUR_LINES ? 16U : g_text_length;
    const char *text = g_text[g_job == JOB_FOUR_LINES ? g_page / 2U : 0U];
    for (uint8_t i = 0U; i < count; i++)
    {
      uint8_t index = character_index(text[i], size);
      for (uint8_t j = 0U; j < width; j++)
      {
        g_frame[1U + i * width + j] = size == 2U ?
            F8X16[(uint16_t)index * 16U + (g_page & 1U) * 8U + j] : F6x8[index][j];
      }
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
  g_ready = false;
  g_job = JOB_INIT;
  g_phase = PHASE_DELAY;
  g_page = 0U;
  g_page_end = 8U;
  g_x = 0U;
  g_error = OLED_OK;
  g_delay_start = OLEDPort_Now();
  return OLED_OK;
}

void OLED_Task(void)
{
  if (!OLEDPort_IsForeground())
  {
    return;
  }
  if (g_job == JOB_NONE)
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
      finish(result); return;
    }
    g_waiting = false;
  }
  switch (g_phase)
  {
    case PHASE_DELAY:
      if ((uint32_t)(OLEDPort_Now() - g_delay_start) < OLED_POWER_ON_DELAY_MS)
      {
        return;
      }
      g_frame[0] = 0x00U;
      memcpy(&g_frame[1], g_init_commands, sizeof(g_init_commands));
      send(sizeof(g_init_commands) + 1U, PHASE_POSITION);
      break;
    case PHASE_POSITION:
    {
      uint8_t x = (uint8_t)(g_x + OLED_COLUMN_OFFSET);
      g_frame[0] = 0x00U;
      g_frame[1] = (uint8_t)(0xB0U + g_page);
      g_frame[2] = (uint8_t)(x & 0x0FU);
      g_frame[3] = (uint8_t)(0x10U | (x >> 4));
      send(4U, PHASE_DATA);
      break;
    }
    case PHASE_DATA:
    {
      uint16_t length = g_job == JOB_TEXT ?
          (uint16_t)(g_text_length * (g_size == 2U ? 8U : 6U)) : OLED_WIDTH;
      Phase next;
      render_page();
      g_page++;
      next = g_page < g_page_end ? PHASE_POSITION :
          (g_job == JOB_INIT ? PHASE_ON : PHASE_FINISH);
      send(length + 1U, next);
      break;
    }
    case PHASE_ON:
      g_frame[0] = 0x00U;
      g_frame[1] = 0xAFU;
      send(2U, PHASE_FINISH);
      break;
    case PHASE_FINISH:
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
  return g_ready;
}
OLED_Result OLED_GetLastError(void)
{
  return g_error;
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
  g_error = OLED_OK;
  return OLED_OK;
}

OLED_Result OLED_CLS(void)
{
  return OLED_Fill(0U);
}

static OLED_Result raw_request(uint8_t control, const uint8_t *data, uint8_t length)
{
  OLED_Result result = available(false);
  if (result != OLED_OK)
  {
    return result;
  }
  g_frame[0] = control;
  memcpy(&g_frame[1], data, length);
  g_job = JOB_RAW;
  g_error = OLED_OK;
  send((uint16_t)length + 1U, PHASE_FINISH);
  return g_job == JOB_NONE ? g_error : OLED_OK;
}

OLED_Result I2C_WriteByte(uint8_t addr, uint8_t data)
{
  if (addr != 0U && addr != 0x40U)
  {
    return reject(OLED_ERR_PARAM);
  }
  return raw_request(addr, &data, 1U);
}

OLED_Result WriteCmd(uint8_t command)
{
  return I2C_WriteByte(0U, command);
}
OLED_Result WriteData(uint8_t data)
{
  return I2C_WriteByte(0x40U, data);
}

OLED_Result OLED_ON(void)
{
  const uint8_t data[] = {0x8D, 0x14, 0xAF};
  return raw_request(0U, data, sizeof(data));
}

OLED_Result OLED_OFF(void)
{
  const uint8_t data[] = {0xAE, 0x8D, 0x10};
  return raw_request(0U, data, sizeof(data));
}

OLED_Result OLED_SetPos(uint8_t x, uint8_t page)
{
  uint8_t data[3];
  if (x >= OLED_WIDTH || page >= 8U)
  {
    return reject(OLED_ERR_PARAM);
  }
  x = (uint8_t)(x + OLED_COLUMN_OFFSET);
  data[0] = (uint8_t)(0xB0U + page);
  data[1] = (uint8_t)(x & 0x0FU);
  data[2] = (uint8_t)(0x10U | (x >> 4));
  return raw_request(0U, data, sizeof(data));
}

OLED_Result OLED_ShowString(uint8_t line, uint8_t column, const char *text, uint8_t size)
{
  uint8_t width = size == 2U ? 8U : 6U;
  uint8_t columns = (uint8_t)(OLED_WIDTH / width);
  uint8_t rows = size == 2U ? 4U : 8U;
  uint8_t count = 0U;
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
  memset(g_text[0], 0, sizeof(g_text[0]));
  while (count < columns - column + 1U && text[count] != '\0')
  {
    g_text[0][count] = text[count];
    count++;
  }
  g_error = OLED_OK;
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
  const char text[] = {ch, '\0'};
  return OLED_ShowString(line, column, text, size);
}

OLED_Result OLED_ShowFourLines(const char *a, const char *b, const char *c, const char *d)
{
  const char *lines[] = {a, b, c, d};
  OLED_Result result = available(false);
  if (result != OLED_OK)
  {
    return result;
  }
  memset(g_text, ' ', sizeof(g_text));
  for (uint8_t row = 0U; row < 4U; row++)
  {
    for (uint8_t i = 0U; lines[row] != NULL && i < 16U && lines[row][i] != '\0'; i++)
    {
      g_text[row][i] = lines[row][i];
    }
  }
  g_job = JOB_FOUR_LINES;
  g_phase = PHASE_POSITION;
  g_page = 0U;
  g_page_end = 8U;
  g_x = 0U;
  g_error = OLED_OK;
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
  uint32_t magnitude = number < 0 ? 0U - (uint32_t)number : (uint32_t)number;
  if (length == 0U || length > 10U)
  {
    return reject(OLED_ERR_PARAM);
  }
  text[0] = number < 0 ? '-' : '+';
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
  char text[33];
  if (length == 0U || length > 32U)
  {
    return reject(OLED_ERR_PARAM);
  }
  format_unsigned(text, number, length, 2U);
  return OLED_ShowString(line, column, text, size);
}
