#ifndef KEY_H
#define KEY_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
  KEY_ID_1 = 0,
  KEY_ID_2,
  KEY_ID_3,
  KEY_ID_4,
  KEY_COUNT
} Key_Id;

typedef enum
{
  KEY_EVENT_PRESSED = 1,
  KEY_EVENT_RELEASED = 2
} Key_EventType;

typedef struct
{
  uint32_t timestamp_ms;
  uint8_t key;  /* Key_Id，KEY1 对应 0 */
  uint8_t type; /* Key_EventType */
} Key_Event;

/* 在 GPIO 初始化完成后调用。 */
void Key_Init(void);

/* 在 SysTick 1 ms 中断中调用。 */
void Key_Tick1ms(void);

/* 由 EXTI 边沿回调触发 KEY1～KEY3 消抖唤醒。 */
void Key_OnEdge(uint8_t key);

/* 从事件队列弹出一个按键事件；队列为空时返回 false。 */
bool Key_ReadEvent(Key_Event *out);

/* 返回当前稳定按下的位掩码（bit0～bit3 对应 KEY1～KEY4）。 */
uint8_t Key_GetPressedMask(void);

#ifdef __cplusplus
}
#endif

#endif
