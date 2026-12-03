#include "icm45686_port.h"
#include "icm45686_config.h"
#include "main.h"
#include <stddef.h>
#include <string.h>

extern SPI_HandleTypeDef hspi2;

static uint32_t g_cycles_per_us;
static uint8_t g_busy;

int Icm45686Port_Init(void)
{
  uint32_t start;
  if (hspi2.Instance != SPI2 || hspi2.State != HAL_SPI_STATE_READY ||
      hspi2.Init.DataSize != SPI_DATASIZE_8BIT ||
      hspi2.Init.Direction != SPI_DIRECTION_2LINES ||
      hspi2.Init.Mode != SPI_MODE_MASTER || hspi2.Init.NSS != SPI_NSS_SOFT ||
      hspi2.Init.CLKPolarity != SPI_POLARITY_HIGH ||
      hspi2.Init.CLKPhase != SPI_PHASE_2EDGE)
  {
    return -1;
  }
  g_cycles_per_us = SystemCoreClock / 1000000U;
  if (g_cycles_per_us == 0U)
  {
    return -1;
  }
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  start = DWT->CYCCNT;
  __NOP(); __NOP(); __NOP(); __NOP();
  if (DWT->CYCCNT == start)
  {
    return -1;
  }
  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);
  __HAL_SPI_ENABLE(&hspi2);
  return 0;
}

void Icm45686Port_SleepUs(uint32_t us)
{
  /* 启动初始化使用；不依赖 SysTick，CYCCNT 回绕按无符号差值处理。 */
  while (us != 0U)
  {
    uint32_t chunk = us > 1000U ? 1000U : us;
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = chunk * g_cycles_per_us;
    while ((uint32_t)(DWT->CYCCNT - start) < cycles)
    {
      __NOP();
    }
    us -= chunk;
  }
}

static int wait_flag(uint32_t flag, uint8_t set, uint32_t start,
                     uint32_t *budget)
{
  for (;;)
  {
    uint32_t sr = SPI2->SR;
    if ((sr & (SPI_SR_MODF | SPI_SR_OVR)) != 0U)
    {
      return -1;
    }
    /* 周期计数器用于中断内超时；预算使计数器意外停止时也有界退出。 */
    if (*budget == 0U || (uint32_t)(DWT->CYCCNT - start) >=
        ICM45686_SPI_TIMEOUT_US * g_cycles_per_us)
    {
      return -1;
    }
    (*budget)--;
    if (((sr & flag) != 0U) == (set != 0U))
    {
      return 0;
    }
  }
}

static int exchange(uint8_t tx, uint8_t *rx, uint32_t start, uint32_t *budget)
{
  if (wait_flag(SPI_SR_TXE, 1U, start, budget) != 0)
  {
    return -1;
  }
  *(__IO uint8_t *)&SPI2->DR = tx;
  if (wait_flag(SPI_SR_RXNE, 1U, start, budget) != 0)
  {
    return -1;
  }
  *rx = *(__IO uint8_t *)&SPI2->DR;
  return 0;
}

static int transfer(uint8_t reg, uint8_t *rx, const uint8_t *tx, uint32_t len)
{
  uint32_t key, start, budget, saved_cr1;
  uint8_t discard;
  int result = 0;
  if (len == 0U || len > 64U || (rx == NULL && tx == NULL) ||
      g_cycles_per_us == 0U)
  {
    return -1;
  }
  key = __get_PRIMASK();
  __disable_irq();
  if (g_busy || hspi2.State != HAL_SPI_STATE_READY)
  {
    __set_PRIMASK(key);
    return -1;
  }
  g_busy = 1U;
  __set_PRIMASK(key);

  /* SPI2 由本驱动独占；不与 HAL/DMA SPI 传输混用。清理上次残留 RX/OVR。 */
  __HAL_SPI_CLEAR_OVRFLAG(&hspi2);
  saved_cr1 = SPI2->CR1 | SPI_CR1_SPE;
  SPI2->CR1 = saved_cr1;
  start = DWT->CYCCNT;
  budget = ICM45686_SPI_TIMEOUT_US * g_cycles_per_us;
  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_RESET);
  if (exchange(reg, &discard, start, &budget) != 0)
  {
    result = -1;
  }
  for (uint32_t i = 0U; i < len && result == 0; i++)
  {
    uint8_t value;
    result = exchange(tx != NULL ? tx[i] : 0U, &value, start, &budget);
    if (result == 0 && rx != NULL)
    {
      rx[i] = value;
    }
  }
  if (result == 0)
  {
    result = wait_flag(SPI_SR_BSY, 0U, start, &budget);
  }
  if (result != 0)
  {
    __HAL_SPI_DISABLE(&hspi2);
  }
  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);
  if (result != 0)
  {
    __HAL_SPI_CLEAR_OVRFLAG(&hspi2);
    SPI2->CR1 = saved_cr1;
  }
  __DMB();
  g_busy = 0U;
  return result;
}

int Icm45686Port_ReadReg(uint8_t reg, uint8_t *buf, uint32_t len)
{
  if (buf == NULL || len == 0U || len > 64U)
  {
    return -1;
  }
  /* 厂家函数部分路径会在失败后继续处理局部数据，先清零避免未初始化值。 */
  memset(buf, 0, len);
  return transfer((uint8_t)(reg | 0x80U), buf, NULL, len);
}

int Icm45686Port_WriteReg(uint8_t reg, const uint8_t *buf, uint32_t len)
{
  if (buf == NULL)
  {
    return -1;
  }
  return transfer((uint8_t)(reg & 0x7FU), NULL, buf, len);
}
