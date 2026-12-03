#ifndef GRAYSCALE_PORT_H
#define GRAYSCALE_PORT_H

#include <stdint.h>

/* 返回原始电平位图：bit0～bit7 对应 PIN0～PIN7。 */
uint8_t GrayscalePort_ReadRaw(void);

#endif /* GRAYSCALE_PORT_H */
