#ifndef KEY_PORT_H
#define KEY_PORT_H

#include <stdint.h>

/* 一次性读取 KEY1～KEY4 当前有效状态位掩码（bit0～bit3，1 表示处于按下电平）。 */
uint8_t KeyPort_ReadMask(void);

#endif
