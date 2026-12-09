/**
 ******************************************************************************
 * @file    uart.h
 * @brief   STM32 调试串口驱动 — 基于 HAL_UART + DMA DMA 字节流收发
 *
 * 设计要点:
 *   - 针对 STM32F103C8T6 精简: 仅服务已启用的 USART1 调试串口
 *   - 高效非阻塞收发: TX 512B 环形连续段零拷贝 DMA 直发; RX DMA 循环 + 块拷贝入环
 *   - 仅提供字节流收发；命令解析与 FireWater 格式由 debug_serial 负责
 ******************************************************************************
 */
#ifndef __UART_H
#define __UART_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
  UART_P1 = 0, /* USART1: PA9(TX) PA10(RX), DMA1-CH4(TX) DMA1-CH5(RX) */
  UART_PMAX
} UART_Port;

typedef enum
{
  UART_OK = 0,
  UART_ERR_PARAM = -1,
  UART_ERR_BUSY = -2,
  UART_ERR_FULL = -3,
  UART_ERR_NOTOPEN = -4
} UART_Status;

typedef struct
{
  uint32_t rx_bytes;
  uint32_t tx_bytes;
  uint32_t rx_overflow;
  uint32_t tx_overflow;
  uint32_t uart_errors;
} UART_Stats;

UART_Status UART_Open(UART_Port port);
UART_Status UART_Close(UART_Port port);
/* 单前台生产者；仅入队，主循环 UART_Task() 统一启动 DMA。 */
UART_Status UART_Send(UART_Port port, const uint8_t *data, uint16_t len, uint16_t *written);
uint8_t UART_IsSending(UART_Port port);
uint16_t UART_Available(UART_Port port);
uint16_t UART_Read(UART_Port port, uint8_t *buf, uint16_t max_len);
void UART_Task(void);
const UART_Stats *UART_GetStats(UART_Port port);

#ifdef __cplusplus
}
#endif

#endif /* __UART_H */
