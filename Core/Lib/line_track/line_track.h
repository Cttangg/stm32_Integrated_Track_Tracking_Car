#ifndef LINE_TRACK_H
#define LINE_TRACK_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
  LINE_TRACK_IDLE = 0,
  LINE_TRACK_RUNNING,
  LINE_TRACK_DONE,
  LINE_TRACK_LOST,
  LINE_TRACK_WIDE,
  LINE_TRACK_FAULT
} LineTrack_State;

typedef struct
{
  int16_t error_01mm;  /* 当前横向位置误差，单位 0.1 mm，右偏为正 */
  int16_t dv_mmps;     /* 当前差速输出，单位 mm/s，左轮加、右轮减 */
  int16_t base_mmps;   /* 当前降速后基准车速，单位 mm/s */
  uint8_t bitmap;      /* 经 3 拍多数表决后的灰度位图，bit0 为最左 */
  uint8_t state;       /* LineTrack_State */
} LineTrack_Status;

/* 前台启动纯灰度循迹；巡航速度与限时超界返回 false。 */
bool LineTrack_Start(int32_t cruise_mmps, uint32_t run_ms);

/* 仅释放外环控制权，不主动修改电机输出。 */
void LineTrack_Stop(void);

/* 在线设置外环 PD 增益：kp_milli 范围 0..50000，kd_ms 范围 0..2000。 */
bool LineTrack_SetGains(int32_t kp_milli, int32_t kd_ms);

/* SysTick 1 ms 节拍调用：采样灰度、3 拍多数表决并累计连续段中心。 */
void LineTrack_Tick1ms(void);

/* 主循环前台调用：每 5 ms 更新一次 PD 差速并下发左右轮目标速度。 */
void LineTrack_Task(void);

/* 读取最新状态快照。 */
void LineTrack_GetStatus(LineTrack_Status *out);

#ifdef __cplusplus
}
#endif

#endif /* LINE_TRACK_H */
