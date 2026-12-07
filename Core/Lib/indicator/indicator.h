#ifndef INDICATOR_H
#define INDICATOR_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 在 CubeMX GPIO 初始化后调用，默认关闭 LED 和有源蜂鸣器。 */
void Indicator_Init(void);
/* true 输出高电平开启，false 输出低电平关闭；无阻塞等待。 */
void LED_Set(bool on);
void Buzzer_Set(bool on);

#ifdef __cplusplus
}
#endif

#endif
