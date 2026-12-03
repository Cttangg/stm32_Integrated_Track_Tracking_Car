/**
 ******************************************************************************
 * @file    uart.h
 * @brief   STM32 调试串口驱动 — 基于 HAL_UART + DMA 零拷贝收发与帧解析
 *
 * 设计要点:
 *   - 针对 STM32F103C8T6 精简: 仅服务已启用的 USART1 调试串口
 *   - 高效非阻塞收发: TX 1024B 环形连续段零拷贝 DMA 直发; RX DMA 循环 + 块拷贝入环
 *   - 可插拔帧协议: 无注册协议时零开销保留原始字节流供 UART_Read 读取
 ******************************************************************************
 */
#ifndef __UART_H
#define __UART_H

#include "main.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define UART_FRAME_BUF_SIZE 128U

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

typedef uint16_t (*UART_FrameGetLength)(const uint8_t *buf);
typedef uint8_t (*UART_FrameCheck)(const uint8_t *buf, uint16_t len);
typedef void (*UART_FrameCallback)(UART_Port port, uint8_t *data, uint16_t len);

typedef struct UART_Frame
{
  /* 用户配置 */
  uint8_t header[4];
  uint8_t header_len;    /* 0=逐字节回调; 1..4=帧头长度 */
  uint8_t length_offset; /* 长度字段相对帧首偏移 */
  uint8_t length_size;   /* 长度字段字节数 1..4 */
  uint8_t state;         /* 内部状态（勿改） */
  uint16_t max_len;      /* 整帧最大长度，不超过 UART_FRAME_BUF_SIZE */
  uint16_t expected_len; /* 内部期望长度（勿改） */
  UART_FrameGetLength get_length;
  UART_FrameCheck check;
  UART_FrameCallback callback;
  uint32_t timeout_ms;
  uint32_t last_tick;    /* 内部时间戳（勿改） */
  struct UART_Frame *next;
} UART_Frame;

typedef struct
{
  uint32_t rx_bytes;
  uint32_t tx_bytes;
  uint32_t rx_overflow;
  uint32_t tx_overflow;
  uint32_t uart_errors;
} UART_Stats;

void UART_Init(void);
UART_Status UART_Open(UART_Port port);
UART_Status UART_Close(UART_Port port);
UART_Status UART_Send(UART_Port port, const uint8_t *data, uint16_t len, uint16_t *written);
uint8_t UART_IsSending(UART_Port port);
uint16_t UART_Available(UART_Port port);
uint16_t UART_Read(UART_Port port, uint8_t *buf, uint16_t max_len);
UART_Status UART_RegisterFrame(UART_Port port, UART_Frame *frame);
void UART_Task(void);
const UART_Stats *UART_GetStats(UART_Port port);

#ifdef __cplusplus
}
#endif

#endif /* __UART_H */
