#ifndef AC_TEST_H
#define AC_TEST_H

#include "heading_hold.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum
{
  AC_TEST_IDLE = 0,
  AC_TEST_RUNNING,
  AC_TEST_LINE_REACHED,
  AC_TEST_TIMEOUT,
  AC_TEST_FAULT,
  AC_TEST_CANCELLED
} AcTest_State;

typedef struct
{
  HeadingHold_Status heading; /* 停机后保留最后一次运行观测。 */
  uint32_t elapsed_ms;
  uint8_t bitmap;
  uint8_t state;
} AcTest_Status;

/* 前台接口。启动要求原始及表决灰度均为全白，IMU已校准且连续有效。
 * 成功后接管航向外环；运动中按原有3拍多数表决结果，任意探头见黑即停。
 * 目标角相对本次启动方向，不会先原地旋转；完成仅代表捕线，不代表到达C。 */
bool AcTest_Start(int32_t cruise_mmps, int32_t rel_deg);
void AcTest_Task(void);
/* 仅解除本测试所有权，供新控制命令接管；调用者负责停机或下发新目标。 */
void AcTest_Release(void);
void AcTest_GetStatus(AcTest_Status *out);

#endif
