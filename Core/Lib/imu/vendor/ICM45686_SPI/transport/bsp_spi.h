#ifndef _BSP_SPI_H__
#define _BSP_SPI_H__

#include "ti_msp_dl_config.h"

/* CS 引脚输出控制
 * x=0 时输出低电平
 * x=1 时输出高电平
 */
#define SPI_CS(x)  ( (x) ? DL_GPIO_setPins(CS_PORT,CS_PIN_PIN) : DL_GPIO_clearPins(CS_PORT,CS_PIN_PIN) )

/**
 * @brief  SPI 收发一个字节（全双工）
 * @param  dat  要发送的数据
 * @return      接收到的数据
 * @note   优化：只等一次 DL_SPI_isBusy——发完 TX 后 RX 数据已在 FIFO 中
 */
static inline uint8_t spi_read_write_byte(uint8_t dat)
{
    DL_SPI_transmitData8(SPI_INST, dat);   /* 写入 TX FIFO */
    while (DL_SPI_isBusy(SPI_INST));       /* 等待传输完成（TX + RX 同时完成） */
    return DL_SPI_receiveData8(SPI_INST);  /* 读取 RX FIFO */
}

#endif
