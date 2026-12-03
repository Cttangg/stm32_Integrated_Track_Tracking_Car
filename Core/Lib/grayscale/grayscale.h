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

/* 传入同一次 Grayscale_Read() 的结果，判断函数不重新采样。 */
bool Grayscale_IsAllBlack(uint8_t data);
bool Grayscale_IsAllWhite(uint8_t data);

#ifdef __cplusplus
}
#endif

#endif /* GRAYSCALE_H */
