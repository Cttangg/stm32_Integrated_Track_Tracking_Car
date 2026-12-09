#ifndef UART_TEST_MAIN_H
#define UART_TEST_MAIN_H
#include <stdint.h>
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
typedef struct {uint32_t State, counter;} DMA_HandleTypeDef;
typedef struct {uint32_t CR1, CR3;} USART_TypeDef;
typedef struct { USART_TypeDef *Instance; DMA_HandleTypeDef *hdmarx,*hdmatx; uint32_t RxEventType,ErrorCode,RxState,gState; } UART_HandleTypeDef;
#define __DMB() ((void)0)
#define __get_PRIMASK() 0U
#define __disable_irq() ((void)0)
#define __set_PRIMASK(v) ((void)(v))
#define __HAL_DMA_GET_COUNTER(h) ((h)->counter)
#define HAL_UART_RXEVENT_TC 1U
#define HAL_UART_STATE_BUSY_RX 2U
#define HAL_UART_STATE_BUSY_TX 3U
#define HAL_UART_STATE_BUSY_TX_RX 4U
#define HAL_DMA_STATE_BUSY 1U
#define HAL_UART_ERROR_DMA 16U
#define USART_CR3_DMAR 1U
#define USART_CR3_DMAT 2U
#define USART_CR1_TCIE 4U
uint32_t HAL_GetTick(void);
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *h,uint8_t *p,uint16_t n);
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *h,uint8_t *p,uint16_t n);
HAL_StatusTypeDef HAL_UART_Abort(UART_HandleTypeDef *h);
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *h);
HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef *h);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *h,uint16_t size);
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *h);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *h);
#endif
