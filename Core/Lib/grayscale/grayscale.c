#include "grayscale.h"
#include "grayscale_config.h"
#include "grayscale_port.h"

uint8_t Grayscale_ReadRaw(void)
{
  return GrayscalePort_ReadRaw();
}

uint8_t Grayscale_Read(void)
{
  return (uint8_t)(GrayscalePort_ReadRaw() ^ GRAYSCALE_INVERT_MASK);
}
