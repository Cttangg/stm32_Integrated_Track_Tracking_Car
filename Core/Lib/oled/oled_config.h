#ifndef OLED_CONFIG_H
#define OLED_CONFIG_H

/* 沿用 TI 库的 SSD1306 兼容 128×64 配置，实际屏幕待板上确认。 */
#define OLED_WIDTH 128U
#define OLED_HEIGHT 64U
#ifndef OLED_ADDRESS_7BIT
#define OLED_ADDRESS_7BIT 0x3CU
#endif
#define OLED_POWER_ON_DELAY_MS 200U
#define OLED_TRANSFER_TIMEOUT_MS 20U
#define OLED_COLUMN_OFFSET 0U
/* 相对于原先A1/C8方向旋转180度；设为0可恢复原方向。 */
#ifndef OLED_ROTATE_180
#define OLED_ROTATE_180 1U
#endif

#if OLED_ADDRESS_7BIT > 0x7FU
#error "OLED_ADDRESS_7BIT must be a 7-bit address"
#endif

#endif
