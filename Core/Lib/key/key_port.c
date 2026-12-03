#include "key_port.h"
#include "key.h"
#include "key_config.h"
#include "main.h"

uint8_t KeyPort_IsPressed(uint8_t key)
{
  GPIO_PinState level;
  switch (key)
  {
    case KEY_ID_1: level = HAL_GPIO_ReadPin(KEY1_GPIO_Port, KEY1_Pin); break;
    case KEY_ID_2: level = HAL_GPIO_ReadPin(KEY2_GPIO_Port, KEY2_Pin); break;
    case KEY_ID_3: level = HAL_GPIO_ReadPin(KEY3_GPIO_Port, KEY3_Pin); break;
    case KEY_ID_4: level = HAL_GPIO_ReadPin(KEY4_GPIO_Port, KEY4_Pin); break;
    default: return 0U;
  }
  return (uint8_t)((level == GPIO_PIN_RESET) ^ ((KEY_ACTIVE_HIGH_MASK >> key) & 1U));
}

void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
  switch (pin)
  {
    case KEY1_Pin: Key_OnEdge(KEY_ID_1); break;
    case KEY2_Pin: Key_OnEdge(KEY_ID_2); break;
    case KEY3_Pin: Key_OnEdge(KEY_ID_3); break;
    default: break;
  }
}
