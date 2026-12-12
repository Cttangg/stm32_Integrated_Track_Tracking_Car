#ifndef IMU_ATTITUDE_H
#define IMU_ATTITUDE_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
  float roll_deg;
  float pitch_deg;
  float yaw_deg;       /* 相对初始化方向，[-180,180)。六轴无法消除长期漂移。 */
  float yaw_rate_dps;  /* 欧拉航向角变化率，接近俯仰奇异点时无效。 */
  float gyro_dps[3];   /* 映射、扣除零偏后的机体角速度。 */
  uint32_t timestamp_ms;
  uint32_t missed_samples;
  bool calibrated;
  bool valid;         /* 最近一次更新有效且未过期，不保证历史无漏帧。 */
  bool heading_continuous; /* 校准后未出现漏帧/采样错误；中断后需重新初始化恢复。 */
  bool yaw_rate_valid;
} ImuAttitude_Sample;

/* 所有接口仅从主循环调用；Init也可用于显式重新校准。 */
void ImuAttitude_Init(void);
void ImuAttitude_Task(void);
/* 仅查询零偏校准是否完成，不计算欧拉角；不代表实时数据有效。 */
bool ImuAttitude_IsCalibrated(void);
bool ImuAttitude_GetLatest(ImuAttitude_Sample *out);

#endif
