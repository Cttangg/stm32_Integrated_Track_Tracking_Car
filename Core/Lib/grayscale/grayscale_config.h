#ifndef GRAYSCALE_CONFIG_H
#define GRAYSCALE_CONFIG_H

/* 每位对应一路：0 保持电平，1 翻转；默认高电平为黑线。
 * 0xFF 翻转全部通道，也可单独翻转指定通道。仅在此处归一化，避免上层重复翻转。
 */
#ifndef GRAYSCALE_INVERT_MASK
#define GRAYSCALE_INVERT_MASK 0x00U
#endif

#if (GRAYSCALE_INVERT_MASK < 0) || (GRAYSCALE_INVERT_MASK > 0xFFU)
#error "GRAYSCALE_INVERT_MASK must be an 8-bit mask"
#endif

#endif /* GRAYSCALE_CONFIG_H */
