#ifndef MAIN_H
#define MAIN_H

#include <stdint.h>

static inline uint32_t __get_PRIMASK(void)
{
  return 0U;
}

static inline void __disable_irq(void)
{
}

static inline void __set_PRIMASK(uint32_t value)
{
  (void)value;
}

uint32_t HAL_GetTick(void);

#endif /* MAIN_H */
