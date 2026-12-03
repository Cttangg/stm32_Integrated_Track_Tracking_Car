#include "key.h"
#include "key_config.h"
#include "key_port.h"
#include "main.h"
#include <stddef.h>

_Static_assert(KEY_EVENT_QUEUE_SIZE >= 2U &&
  (KEY_EVENT_QUEUE_SIZE & (KEY_EVENT_QUEUE_SIZE - 1U)) == 0U, "Invalid key queue size");
typedef struct
{
  uint32_t changed_ms;
  uint8_t candidate;
  uint8_t pending;
} Key_State;
static Key_State g_keys[KEY_COUNT];
static Key_Event g_events[KEY_EVENT_QUEUE_SIZE];
static volatile uint8_t g_initialized, g_pressed;
static uint8_t g_write, g_read;
static uint32_t g_overflow;

void Key_Init(void)
{
  uint32_t saved = __get_PRIMASK();
  __disable_irq();
  g_initialized = 0U;
  g_pressed = g_write = g_read = 0U;
  g_overflow = 0U;
  for (uint8_t i = 0U; i < KEY_COUNT; i++)
  {
    g_keys[i].candidate = KeyPort_IsPressed(i);
    g_keys[i].pending = 0U;
    g_keys[i].changed_ms = HAL_GetTick();
    g_pressed |= (uint8_t)(g_keys[i].candidate << i);
  }
  g_initialized = 1U;
  __set_PRIMASK(saved);
}

void Key_OnEdge(uint8_t key)
{
  if (!g_initialized || key >= KEY_ID_4) { return; }
  g_keys[key].candidate = KeyPort_IsPressed(key);
  g_keys[key].changed_ms = HAL_GetTick();
  g_keys[key].pending = 1U;
}

void Key_Tick1ms(void)
{
  uint32_t saved, now;
  if (!g_initialized) { return; }
  saved = __get_PRIMASK();
  __disable_irq();
  now = HAL_GetTick();
  for (uint8_t i = 0U; i < KEY_COUNT; i++)
  {
    Key_State *key = &g_keys[i];
    uint8_t pressed;
    /* KEY1?3 ?? EXTI ???????????KEY4 ??????? */
    if (i != KEY_ID_4 && !key->pending) { continue; }
    pressed = KeyPort_IsPressed(i);
    if (pressed != key->candidate)
    {
      key->candidate = pressed;
      key->changed_ms = now;
      key->pending = 1U;
    }
    if (!key->pending || (uint32_t)(now - key->changed_ms) < KEY_DEBOUNCE_MS) { continue; }
    key->pending = 0U;
    if (((g_pressed >> i) & 1U) != pressed)
    {
      uint8_t next = (uint8_t)((g_write + 1U) & (KEY_EVENT_QUEUE_SIZE - 1U));
      g_pressed = (uint8_t)((g_pressed & ~(1U << i)) | (pressed << i));
      if (next == g_read) { g_overflow++; continue; }
      g_events[g_write].timestamp_ms = now;
      g_events[g_write].key = i;
      g_events[g_write].type = pressed ? KEY_EVENT_PRESSED : KEY_EVENT_RELEASED;
      g_write = next;
    }
  }
  __set_PRIMASK(saved);
}

bool Key_ReadEvent(Key_Event *out)
{
  uint32_t saved;
  if (out == NULL) { return false; }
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

uint8_t Key_GetPressedMask(void) { return g_pressed; }
uint32_t Key_GetOverflowCount(void)
{
  uint32_t saved = __get_PRIMASK(), value;
  __disable_irq();
  value = g_overflow;
  __set_PRIMASK(saved);
  return value;
}
