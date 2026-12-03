#include "grayscale.h"
#include "grayscale_config.h"
#include "grayscale_port.h"

uint8_t Grayscale_ReadRaw(void)
{
  return GrayscalePort_ReadRaw();
}

uint8_t Grayscale_Read(void)
{
  return (uint8_t)(Grayscale_ReadRaw() ^ GRAYSCALE_INVERT_MASK);
}

bool Grayscale_IsAllBlack(uint8_t data)
{
  return data == 0xFFU;
}

bool Grayscale_IsAllWhite(uint8_t data)
{
  return data == 0x00U;
}
