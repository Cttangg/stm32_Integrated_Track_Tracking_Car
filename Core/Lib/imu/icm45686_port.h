#ifndef ICM45686_PORT_H
#define ICM45686_PORT_H

#include <stdint.h>

int Icm45686Port_Init(void);
int Icm45686Port_ReadReg(uint8_t reg, uint8_t *buf, uint32_t len);
int Icm45686Port_WriteReg(uint8_t reg, const uint8_t *buf, uint32_t len);
void Icm45686Port_SleepUs(uint32_t us);

#endif
