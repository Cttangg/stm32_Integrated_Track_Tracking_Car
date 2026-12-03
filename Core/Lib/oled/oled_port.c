#include "oled_port.h"
#include "oled_config.h"
#include "main.h"
#include <stddef.h>

extern I2C_HandleTypeDef hi2c1;

static volatile OLED_Result g_result;
static volatile uint8_t g_active;
static uint32_t g_started;

static OLED_Result map_error(uint32_t error)
{
  if ((error & HAL_I2C_ERROR_AF) != 0U)
  {
    return OLED_ERR_NACK;
  }
  if ((error & HAL_I2C_ERROR_ARLO) != 0U)
  {
    return OLED_ERR_ARBITRATION;
  }
  if ((error & HAL_I2C_ERROR_TIMEOUT) != 0U)
  {
    return OLED_ERR_TIMEOUT;
  }
  return OLED_ERR_IO;
}

bool OLEDPort_IsForeground(void)
{
  return __get_IPSR() == 0U && __get_PRIMASK() == 0U;
}

static OLED_Result reset_controller(void)
{
  /* 仅前台使用；取消旧事务后才允许重用缓冲，避免迟到的中断写入新状态。 */
  HAL_NVIC_DisableIRQ(I2C1_EV_IRQn);
  HAL_NVIC_DisableIRQ(I2C1_ER_IRQn);
  g_active = 0U;
  if (HAL_I2C_DeInit(&hi2c1) != HAL_OK)
  {
    return OLED_ERR_IO;
  }
  HAL_NVIC_ClearPendingIRQ(I2C1_EV_IRQn);
  HAL_NVIC_ClearPendingIRQ(I2C1_ER_IRQn);
  return HAL_I2C_Init(&hi2c1) == HAL_OK ? OLED_OK : OLED_ERR_IO;
}

OLED_Result OLEDPort_Init(void)
{
  if (!OLEDPort_IsForeground())
  {
    return OLED_ERR_CONTEXT;
  }
  if (g_active)
  {
    return OLED_ERR_BUSY;
  }
  if (hi2c1.Instance != I2C1 || hi2c1.Init.AddressingMode != I2C_ADDRESSINGMODE_7BIT)
  {
    return OLED_ERR_NOT_READY;
  }
  if ((hi2c1.State != HAL_I2C_STATE_READY ||
       __HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY) != RESET) &&
      reset_controller() != OLED_OK)
  {
    return OLED_ERR_IO;
  }
  if (!NVIC_GetEnableIRQ(I2C1_EV_IRQn) || !NVIC_GetEnableIRQ(I2C1_ER_IRQn))
  {
    return OLED_ERR_NOT_READY;
  }
  g_result = OLED_OK;
  return OLED_OK;
}

OLED_Result OLEDPort_Start(uint8_t *frame, uint16_t length)
{
  HAL_StatusTypeDef status;
  if (!OLEDPort_IsForeground())
  {
    return OLED_ERR_CONTEXT;
  }
  if (frame == NULL || length < 2U || length > OLED_WIDTH + 1U)
  {
    return OLED_ERR_PARAM;
  }
  if (g_active || hi2c1.State != HAL_I2C_STATE_READY)
  {
    return OLED_ERR_BUSY;
  }
  /* 避免进入 F1 HAL 中断接口启动前的 BUSY 轮询等待。 */
  if (__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY) != RESET)
  {
    return OLED_ERR_BUSY;
  }
  g_started = HAL_GetTick();
  g_result = OLED_PENDING;
  g_active = 1U;
  status = HAL_I2C_Master_Transmit_IT(&hi2c1, (uint16_t)(OLED_ADDRESS_7BIT << 1), frame, length);
  if (status != HAL_OK)
  {
    g_active = 0U;
    g_result = status == HAL_BUSY ? OLED_ERR_BUSY :
        (status == HAL_TIMEOUT ? OLED_ERR_TIMEOUT : map_error(hi2c1.ErrorCode));
    return g_result;
  }
  return OLED_OK;
}

OLED_Result OLEDPort_Poll(void)
{
  if (!OLEDPort_IsForeground())
  {
    return OLED_ERR_CONTEXT;
  }
  if (g_active && (uint32_t)(HAL_GetTick() - g_started) >= OLED_TRANSFER_TIMEOUT_MS)
  {
    /* 关中断后复查，避免完成回调恰好发生在超时判断和取消之间。 */
    HAL_NVIC_DisableIRQ(I2C1_EV_IRQn);
    HAL_NVIC_DisableIRQ(I2C1_ER_IRQn);
    if (g_active)
    {
      (void)reset_controller();
      g_result = OLED_ERR_TIMEOUT;
    }
    else
    {
      HAL_NVIC_EnableIRQ(I2C1_EV_IRQn);
      HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);
    }
  }
  return g_result;
}

uint32_t OLEDPort_Now(void)
{
  return HAL_GetTick();
}

void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
  if (hi2c == &hi2c1 && g_active)
  {
    g_result = OLED_OK;
    g_active = 0U;
  }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
  if (hi2c == &hi2c1 && g_active)
  {
    g_result = map_error(hi2c->ErrorCode);
    g_active = 0U;
  }
}
