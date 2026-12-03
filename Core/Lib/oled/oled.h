#ifndef OLED_H
#define OLED_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
  OLED_OK = 0,
  OLED_PENDING = 1,
  OLED_ERR_TIMEOUT = -1,
  OLED_ERR_NACK = -2,
  OLED_ERR_ARBITRATION = -3,
  OLED_ERR_IO = -4,
  OLED_ERR_PARAM = -5,
  OLED_ERR_BUSY = -6,
  OLED_ERR_CONTEXT = -7,
  OLED_ERR_NOT_READY = -8
} OLED_Result;

#define OLED_ERR_NONE OLED_OK
#define Max_Column 128U
#define Max_Row 64U

/* 所有写接口均为前台异步请求：返回 OK 仅代表已接受。
 * 主循环必须调用 OLED_Task()；忙时拒绝新请求，不覆盖发送中的缓冲区。
 * Init 异步完成上电等待、屏幕配置、清屏和开屏，无需紧接着调用 CLS。
 */
OLED_Result OLED_Init(void);
void OLED_Task(void);
bool OLED_IsBusy(void);
bool OLED_IsReady(void);
OLED_Result OLED_GetLastError(void);
OLED_Result OLED_Fill(uint8_t data);
OLED_Result OLED_CLS(void);
OLED_Result OLED_ON(void);
OLED_Result OLED_OFF(void);

/* 保留 TI 函数名；这些接口同样异步，需要逐个等待完成。addr 是控制字节。 */
OLED_Result I2C_WriteByte(uint8_t addr, uint8_t data);
OLED_Result WriteCmd(uint8_t command);
OLED_Result WriteData(uint8_t data);
OLED_Result OLED_SetPos(uint8_t x, uint8_t page);

/* line/column 从 1 开始；字号 1：6×8、8行21列；字号 2：8×16、4行16列。
 * 字符串截断到当前行右边界，不自动换行；不支持中文。
 */
OLED_Result OLED_ShowChar(uint8_t line, uint8_t column, char ch, uint8_t size);
OLED_Result OLED_ShowString(uint8_t line, uint8_t column, const char *text, uint8_t size);
OLED_Result OLED_ShowFourLines(const char *a, const char *b, const char *c, const char *d);
OLED_Result OLED_ShowNum(uint8_t line, uint8_t column, uint32_t number, uint8_t length, uint8_t size);
OLED_Result OLED_ShowSignedNum(uint8_t line, uint8_t column, int32_t number, uint8_t length, uint8_t size);
OLED_Result OLED_ShowHexNum(uint8_t line, uint8_t column, uint32_t number, uint8_t length, uint8_t size);
OLED_Result OLED_ShowBinNum(uint8_t line, uint8_t column, uint32_t number, uint8_t length, uint8_t size);

#ifdef __cplusplus
}
#endif

#endif
