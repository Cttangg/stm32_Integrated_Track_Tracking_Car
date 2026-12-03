#ifndef OLED_PORT_H
#define OLED_PORT_H

#include "oled.h"

OLED_Result OLEDPort_Init(void);
bool OLEDPort_IsForeground(void);
/* frame 必须保持有效且不变，直至 Poll 不再返回 PENDING。 */
OLED_Result OLEDPort_Start(uint8_t *frame, uint16_t length);
OLED_Result OLEDPort_Poll(void);
uint32_t OLEDPort_Now(void);

#endif
