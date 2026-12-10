#ifndef MOTOR_SPIN_TEST_H
#define MOTOR_SPIN_TEST_H
#include "motor.h"

#ifdef MOTOR_SPIN_TEST
#define MOTOR_SPIN_POINTS 256U
#define MOTOR_SPIN_MAX_SPEED_MILLI 6856 /* 约200 mm/s，测试版默认上限。 */
#define MOTOR_SPIN_SINGLE_MAX_SPEED_MILLI 23996 /* 约700 mm/s，单轮中速测试上限。 */
typedef enum
{
  MOTOR_SPIN_IDLE, MOTOR_SPIN_WAIT_STOP, MOTOR_SPIN_BASELINE,
  MOTOR_SPIN_CAPTURE, MOTOR_SPIN_COAST, MOTOR_SPIN_READY, MOTOR_SPIN_READING
} MotorSpin_State;
typedef enum
{
  MOTOR_SPIN_COMPLETE, MOTOR_SPIN_ABORTED, MOTOR_SPIN_STOP_TIMEOUT,
  MOTOR_SPIN_BASE_TIMEOUT, MOTOR_SPIN_COAST_TIMEOUT,
  MOTOR_SPIN_WRONG_DIRECTION, MOTOR_SPIN_IMBALANCE
} MotorSpin_Reason;
typedef struct
{
  int32_t from, to;
  int32_t kp[2], ki[2];
  uint16_t sequence, count;
  uint8_t state, reason, mode; /* 0双轮反向，1仅电机1，2仅电机2。 */
} MotorSpin_Info;
typedef struct
{
  int32_t speed[2];
  int16_t pwm[2];
  uint16_t elapsed_ms;
} MotorSpin_Point;

/* from/to为左轮目标，右轮始终取负；from=0起转，to=0记录停机。
 * 非零from与to必须同号；hold为阶跃后保持时间，256..5000 ms。 */
Motor_Result MotorSpin_Start(int32_t from, int32_t to, uint32_t hold_ms);
Motor_Result MotorSpin_StartWheel(Motor_Id id, int32_t from, int32_t to, uint32_t hold_ms);
void MotorSpin_GetInfo(MotorSpin_Info *out);
Motor_Result MotorSpin_BeginRead(void);
Motor_Result MotorSpin_Read(uint16_t index, MotorSpin_Point *out);
void MotorSpin_Release(void);
#endif
#endif
