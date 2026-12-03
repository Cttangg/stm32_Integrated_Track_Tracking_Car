#ifndef OLED_TEST_MAIN_H
#define OLED_TEST_MAIN_H
#include <stdint.h>
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef struct { uint32_t AddressingMode; } I2C_InitTypeDef;
typedef struct
{
  void *Instance;
  I2C_InitTypeDef Init;
  uint32_t State;
  uint32_t ErrorCode;
} I2C_HandleTypeDef;
#define I2C1 ((void *)1)
#define HAL_I2C_STATE_READY 1U
#define I2C_ADDRESSINGMODE_7BIT 7U
#define I2C1_EV_IRQn 0
#define I2C1_ER_IRQn 1
#define HAL_I2C_ERROR_AF 1U
#define HAL_I2C_ERROR_ARLO 2U
#define HAL_I2C_ERROR_TIMEOUT 4U
#define I2C_FLAG_BUSY 1U
#define RESET 0U
extern uint32_t test_ipsr, test_primask, test_bus_busy;
#define __get_IPSR() test_ipsr
#define __get_PRIMASK() test_primask
#define __HAL_I2C_GET_FLAG(handle, flag) (test_bus_busy)
uint32_t HAL_GetTick(void);
void HAL_NVIC_DisableIRQ(int irq);
void HAL_NVIC_EnableIRQ(int irq);
void HAL_NVIC_ClearPendingIRQ(int irq);
uint32_t NVIC_GetEnableIRQ(int irq);
HAL_StatusTypeDef HAL_I2C_Init(I2C_HandleTypeDef *handle);
HAL_StatusTypeDef HAL_I2C_DeInit(I2C_HandleTypeDef *handle);
HAL_StatusTypeDef HAL_I2C_Master_Transmit_IT(I2C_HandleTypeDef *handle, uint16_t address,
                                           uint8_t *data, uint16_t length);
void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *handle);
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *handle);
#endif
