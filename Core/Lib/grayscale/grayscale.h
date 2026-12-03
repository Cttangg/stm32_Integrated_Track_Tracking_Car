#ifndef GRAYSCALE_H
#define GRAYSCALE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define GRAYSCALE_CHANNEL_COUNT 8U

/* bit0～bit7 对应车头从左到右的 PIN0～PIN7。GPIO 由 CubeMX 初始化。 */
uint8_t Grayscale_ReadRaw(void);

/* 应用翻转掩码后，1 表示黑线，0 表示白底。 */
uint8_t Grayscale_Read(void);

/* 传入同一次 Grayscale_Read() 的结果，内联比较零调用开销。 */
static inline bool Grayscale_IsAllBlack(uint8_t data)
{
  return data == 0xFFU;
}

static inline bool Grayscale_IsAllWhite(uint8_t data)
{
  return data == 0x00U;
}

#ifdef __cplusplus
}
#endif

#endif /* GRAYSCALE_H */
