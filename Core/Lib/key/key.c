#include "key.h"
#include "key_config.h"
#include "key_port.h"
#include "main.h"
#include <stddef.h>

_Static_assert(KEY_EVENT_QUEUE_SIZE >= 2U &&
               (KEY_EVENT_QUEUE_SIZE & (KEY_EVENT_QUEUE_SIZE - 1U)) == 0U,
               "Invalid key queue size");

static Key_Event g_events[KEY_EVENT_QUEUE_SIZE];
static uint8_t g_debounce[KEY_COUNT];
static volatile uint8_t g_initialized;
static volatile uint8_t g_pressed;
static volatile uint8_t g_active_mask;
static uint8_t g_candidate;
static uint8_t g_write;
static uint8_t g_read;

void Key_Init(void)
{
  uint32_t saved = __get_PRIMASK();
  __disable_irq();
  g_initialized = 0U;
  g_write = g_read = 0U;
  g_active_mask = 0U;
  for (uint8_t i = 0U; i < KEY_COUNT; i++)
  {
    g_debounce[i] = 0U;
  }
  g_candidate = KeyPort_ReadMask();
  g_pressed = g_candidate;
  g_initialized = 1U;
  __set_PRIMASK(saved);
}

void Key_OnEdge(uint8_t key)
{
  uint32_t saved;
  if (!g_initialized || key >= KEY_ID_4)
  {
    return;
  }
  saved = __get_PRIMASK();
  __disable_irq();
  g_active_mask |= (uint8_t)(1U << key);
  __set_PRIMASK(saved);
}

void Key_Tick1ms(void)
{
  uint8_t raw_mask, active;
  uint32_t saved;

  if (!g_initialized)
  {
    return;
  }

  raw_mask = KeyPort_ReadMask();
  /* 空闲快速路径：KEY1～3 无边沿挂起且 KEY4 电平无变化时直接返回，零关中断开销 */
  if (g_active_mask == 0U && (((raw_mask ^ g_pressed) & (1U << KEY_ID_4)) == 0U))
  {
    return;
  }

  saved = __get_PRIMASK();
  __disable_irq();
  if (((raw_mask ^ g_pressed) & (1U << KEY_ID_4)) != 0U)
  {
    g_active_mask |= (uint8_t)(1U << KEY_ID_4);
  }
  active = g_active_mask;

  for (uint8_t i = 0U; i < KEY_COUNT && active != 0U; i++)
  {
    uint8_t bit = (uint8_t)(1U << i);
    uint8_t level, cand;

    if ((active & bit) == 0U)
    {
      continue;
    }
    active &= (uint8_t)~bit;

    level = (uint8_t)((raw_mask >> i) & 1U);
    cand = (uint8_t)((g_candidate >> i) & 1U);

    if (g_debounce[i] == 0U || level != cand)
    {
      g_candidate = (uint8_t)((g_candidate & ~bit) | (level << i));
      g_debounce[i] = KEY_DEBOUNCE_MS;
      continue;
    }

    if (--g_debounce[i] != 0U)
    {
      continue;
    }

    g_active_mask &= (uint8_t)~bit;
    if (((g_pressed >> i) & 1U) != level)
    {
      uint8_t next = (uint8_t)((g_write + 1U) & (KEY_EVENT_QUEUE_SIZE - 1U));
      g_pressed = (uint8_t)((g_pressed & ~bit) | (level << i));
      if (next != g_read)
      {
        g_events[g_write].timestamp_ms = HAL_GetTick();
        g_events[g_write].key = i;
        g_events[g_write].type = level ? KEY_EVENT_PRESSED : KEY_EVENT_RELEASED;
        g_write = next;
      }
    }
  }
  __set_PRIMASK(saved);
}

bool Key_ReadEvent(Key_Event *out)
{
  uint32_t saved;

  if (out == NULL)
  {
    return false;
  }
  saved = __get_PRIMASK();
  __disable_irq();
  if (g_read == g_write)
  {
    __set_PRIMASK(saved);
    return false;
  }
  *out = g_events[g_read];
  g_read = (uint8_t)((g_read + 1U) & (KEY_EVENT_QUEUE_SIZE - 1U));
  __set_PRIMASK(saved);
  return true;
}

uint8_t Key_GetPressedMask(void)
{
  return g_pressed;
}
