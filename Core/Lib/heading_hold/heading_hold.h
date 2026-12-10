#ifndef HEADING_HOLD_H
#define HEADING_HOLD_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
  HEADING_HOLD_IDLE = 0,
  HEADING_HOLD_RUNNING,
  HEADING_HOLD_FAULT
} HeadingHold_State;

typedef struct
{
  int16_t error_01deg;  /* 运行态为航向误差，空闲态为当前航向角；单位 0.1° */
  int16_t rate_01dps;   /* 当前偏航角速度，单位 0.1 °/s，逆时针为正 */
  int16_t dv_mmps;      /* 当前差速输出，单位 mm/s，左轮加、右轮减 */
  int16_t base_mmps;    /* 当前降速后基准车速，单位 mm/s */
  uint8_t state;        /* HeadingHold_State */
} HeadingHold_Status;

/* 前台启动陀螺仪航向闭环（无限时，需先完成上电 2 s 静止校准）；rel_deg 范围 -180..180。 */
bool HeadingHold_Start(int32_t cruise_mmps, int32_t rel_deg);

/* 仅释放航向外环控制权，不主动修改电机输出。 */
void HeadingHold_Stop(void);

/* 在线设置航向 PD 增益：kp_milli 范围 0..20000，kd_milli 范围 0..2000。 */
bool HeadingHold_SetGains(int32_t kp_milli, int32_t kd_milli);

/* 主循环前台调用：每 5 ms 按最新姿态更新差速并下发左右轮目标速度。 */
void HeadingHold_Task(void);

/* 读取最新状态快照（空闲态输出实时航向角与角速度供 scope 4 核对极性）。 */
void HeadingHold_GetStatus(HeadingHold_Status *out);

#ifdef __cplusplus
}
#endif

#endif /* HEADING_HOLD_H */
