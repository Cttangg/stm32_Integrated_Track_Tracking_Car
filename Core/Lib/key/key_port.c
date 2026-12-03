#include "key_port.h"
#include "key.h"
#include "key_config.h"
#include "main.h"

uint8_t KeyPort_ReadMask(void)
{
  uint8_t high_mask = 0U;

  if (KEY1_GPIO_Port == GPIOC && KEY2_GPIO_Port == GPIOC &&
      KEY3_GPIO_Port == GPIOC && KEY4_GPIO_Port == GPIOA &&
      KEY1_Pin == GPIO_PIN_13 && KEY2_Pin == GPIO_PIN_14 &&
      KEY3_Pin == GPIO_PIN_15 && KEY4_Pin == GPIO_PIN_15)
  {
    high_mask = (uint8_t)(((GPIOC->IDR >> 13) & 0x07U) |
                          (((GPIOA->IDR >> 15) & 0x01U) << 3));
  }
  else
  {
    if ((KEY1_GPIO_Port->IDR & KEY1_Pin) != 0U) { high_mask |= (uint8_t)(1U << 0); }
    if ((KEY2_GPIO_Port->IDR & KEY2_Pin) != 0U) { high_mask |= (uint8_t)(1U << 1); }
    if ((KEY3_GPIO_Port->IDR & KEY3_Pin) != 0U) { high_mask |= (uint8_t)(1U << 2); }
    if ((KEY4_GPIO_Port->IDR & KEY4_Pin) != 0U) { high_mask |= (uint8_t)(1U << 3); }
  }
  return (uint8_t)((high_mask ^ (0x0FU ^ (KEY_ACTIVE_HIGH_MASK & 0x0FU))) & 0x0FU);
}

void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
  switch (pin)
  {
    case KEY1_Pin:
      Key_OnEdge(KEY_ID_1);
      break;
    case KEY2_Pin:
      Key_OnEdge(KEY_ID_2);
      break;
    case KEY3_Pin:
      Key_OnEdge(KEY_ID_3);
      break;
    default:
      break;
  }
}
