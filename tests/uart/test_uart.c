/* 验证真实 UART 驱动的 DMA 所有权、环形边界和错误恢复。 */
#include "main.h"
#include "uart.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static USART_TypeDef instance;
static DMA_HandleTypeDef rx,tx;
UART_HandleTypeDef huart1={.Instance=&instance,.hdmarx=&rx,.hdmatx=&tx};
static uint32_t now;
static uint8_t *rx_buffer,*tx_buffer;
static uint16_t tx_length;
static unsigned tx_starts;
uint32_t HAL_GetTick(void){return now;}
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *h,uint8_t *p,uint16_t n)
{assert(n==64);rx_buffer=p;rx.counter=n;rx.State=HAL_DMA_STATE_BUSY;h->RxState=HAL_UART_STATE_BUSY_RX;instance.CR3|=USART_CR3_DMAR;return HAL_OK;}
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *h,uint8_t *p,uint16_t n)
{(void)h;assert(!tx_buffer);tx_buffer=p;tx_length=n;tx_starts++;return HAL_OK;}
HAL_StatusTypeDef HAL_UART_Abort(UART_HandleTypeDef *h){(void)h;tx_buffer=NULL;return HAL_OK;}
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *h){(void)h;return HAL_OK;}
HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef *h){(void)h;tx_buffer=NULL;return HAL_OK;}
static void complete(void){assert(tx_buffer);tx_buffer=NULL;HAL_UART_TxCpltCallback(&huart1);}
int main(void)
{
 uint8_t data[600],out[64];uint16_t written=99;
 for(unsigned i=0;i<sizeof(data);i++){data[i]=(uint8_t)i;}
 assert(UART_Send(UART_P1,data,1,&written)==UART_ERR_NOTOPEN && written==0);
 assert(UART_Open(UART_P1)==UART_OK && UART_Open(UART_P1)==UART_ERR_BUSY);
 assert(UART_Send(UART_P1,data,600,&written)==UART_ERR_FULL && written==511);
 assert(tx_starts==0);UART_Task();assert(tx_length==511 && memcmp(tx_buffer,data,511)==0);
 assert(UART_Send(UART_P1,data,1,&written)==UART_ERR_FULL && written==0);
 complete();UART_Task();assert(!UART_IsSending(UART_P1));
 assert(UART_Send(UART_P1,data,10,&written)==UART_OK && written==10);
 UART_Task();assert(tx_length==1 && tx_buffer[0]==data[0]);complete();
 UART_Task();assert(tx_length==9 && memcmp(tx_buffer,data+1,9)==0);complete();
 for(unsigned round=0;round<12;round++)
 {
  memcpy(rx_buffer,data,32);rx.counter=32;huart1.RxEventType=0;HAL_UARTEx_RxEventCallback(&huart1,32);
  assert(UART_Read(UART_P1,out,32)==32 && memcmp(out,data,32)==0);
  memcpy(rx_buffer+32,data+32,32);rx.counter=0;huart1.RxEventType=HAL_UART_RXEVENT_TC;HAL_UARTEx_RxEventCallback(&huart1,64);
  assert(UART_Read(UART_P1,out,32)==32 && memcmp(out,data+32,32)==0);
  HAL_UARTEx_RxEventCallback(&huart1,64);assert(UART_Available(UART_P1)==0);
 }
 huart1.ErrorCode=HAL_UART_ERROR_DMA;HAL_UART_ErrorCallback(&huart1);now=2;UART_Task();
 memcpy(rx_buffer,data,3);rx.counter=61;huart1.RxEventType=0;HAL_UARTEx_RxEventCallback(&huart1,3);
 assert(UART_Read(UART_P1,out,3)==3 && memcmp(out,data,3)==0);
 assert(UART_Close(UART_P1)==UART_OK);
 puts("PASS: UART backpressure, TX/RX wrap, DMA ownership and RX recovery");return 0;
}
