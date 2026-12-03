#ifndef IMU_TEST_MAIN_H
#define IMU_TEST_MAIN_H
#include <stdint.h>
typedef struct { uint32_t CYCCNT; } TestDwt;
extern TestDwt test_dwt;
extern uint32_t test_primask;
#define DWT (&test_dwt)
#define __get_IPSR() 0U
#define __get_PRIMASK() test_primask
#define __disable_irq() ((void)(test_primask = 1U))
#define __set_PRIMASK(value) ((void)(test_primask = (value)))
#define __DMB() ((void)0)
uint32_t HAL_GetTick(void);
#endif
