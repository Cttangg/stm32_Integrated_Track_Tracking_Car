#include "grayscale_port.h"
#include "main.h"

uint8_t GrayscalePort_ReadRaw(void)
{
  /* 默认硬件映射：PIN0～PIN3 对应 PB11/PB10/PB1/PB0，PIN4～PIN7 对应 PA5/PA4/PA3/PA2。
   * 引脚匹配时利用 Cortex-M3 单周期 RBIT 指令一次性位反转提取位域，消除 8 路分支。
   */
  if (PIN0_GPIO_Port == GPIOB && PIN1_GPIO_Port == GPIOB &&
      PIN2_GPIO_Port == GPIOB && PIN3_GPIO_Port == GPIOB &&
      PIN4_GPIO_Port == GPIOA && PIN5_GPIO_Port == GPIOA &&
      PIN6_GPIO_Port == GPIOA && PIN7_GPIO_Port == GPIOA &&
      PIN0_Pin == GPIO_PIN_11 && PIN1_Pin == GPIO_PIN_10 &&
      PIN2_Pin == GPIO_PIN_1 && PIN3_Pin == GPIO_PIN_0 &&
      PIN4_Pin == GPIO_PIN_5 && PIN5_Pin == GPIO_PIN_4 &&
      PIN6_Pin == GPIO_PIN_3 && PIN7_Pin == GPIO_PIN_2)
  {
    const uint32_t rb = __RBIT(GPIOB->IDR);
    const uint32_t ra = __RBIT(GPIOA->IDR);
    return (uint8_t)(((rb >> 20) & 0x03U) | ((rb >> 28) & 0x0CU) | ((ra >> 22) & 0xF0U));
  }

  uint8_t data = 0U;
  if ((PIN0_GPIO_Port->IDR & PIN0_Pin) != 0U) { data |= (uint8_t)(1U << 0); }
  if ((PIN1_GPIO_Port->IDR & PIN1_Pin) != 0U) { data |= (uint8_t)(1U << 1); }
  if ((PIN2_GPIO_Port->IDR & PIN2_Pin) != 0U) { data |= (uint8_t)(1U << 2); }
  if ((PIN3_GPIO_Port->IDR & PIN3_Pin) != 0U) { data |= (uint8_t)(1U << 3); }
  if ((PIN4_GPIO_Port->IDR & PIN4_Pin) != 0U) { data |= (uint8_t)(1U << 4); }
  if ((PIN5_GPIO_Port->IDR & PIN5_Pin) != 0U) { data |= (uint8_t)(1U << 5); }
  if ((PIN6_GPIO_Port->IDR & PIN6_Pin) != 0U) { data |= (uint8_t)(1U << 6); }
  if ((PIN7_GPIO_Port->IDR & PIN7_Pin) != 0U) { data |= (uint8_t)(1U << 7); }
  return data;
}
