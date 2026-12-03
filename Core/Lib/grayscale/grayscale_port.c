#include "grayscale_port.h"
#include "main.h"

uint8_t GrayscalePort_ReadRaw(void)
{
  /* 当前 PIN0～PIN3 位于 GPIOB，PIN4～PIN7 位于 GPIOA。
   * 每个端口只读取一次；两个端口的快照不保证在同一时刻取得。
   * 引脚或端口变更时，应同步修改本适配层。
   */
  const uint32_t port_b = GPIOB->IDR;
  const uint32_t port_a = GPIOA->IDR;
  uint8_t data = 0U;

  if ((port_b & PIN0_Pin) != 0U)
  {
    data |= (uint8_t)(1U << 0);
  }
  if ((port_b & PIN1_Pin) != 0U)
  {
    data |= (uint8_t)(1U << 1);
  }
  if ((port_b & PIN2_Pin) != 0U)
  {
    data |= (uint8_t)(1U << 2);
  }
  if ((port_b & PIN3_Pin) != 0U)
  {
    data |= (uint8_t)(1U << 3);
  }
  if ((port_a & PIN4_Pin) != 0U)
  {
    data |= (uint8_t)(1U << 4);
  }
  if ((port_a & PIN5_Pin) != 0U)
  {
    data |= (uint8_t)(1U << 5);
  }
  if ((port_a & PIN6_Pin) != 0U)
  {
    data |= (uint8_t)(1U << 6);
  }
  if ((port_a & PIN7_Pin) != 0U)
  {
    data |= (uint8_t)(1U << 7);
  }

  return data;
}
