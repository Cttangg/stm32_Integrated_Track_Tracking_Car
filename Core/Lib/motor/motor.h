#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>
#include "motor_port.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
  MOTOR_1 = 0,
  MOTOR_2,
  MOTOR_COUNT
} Motor_Id;

typedef enum
{
  MOTOR_OK = 0,
  MOTOR_ERR_PARAM = -1,
  MOTOR_ERR_NOT_READY = -2,
  MOTOR_ERR_HARDWARE = -3
} Motor_Result;

typedef struct
{
  int32_t total_count;      /* 发车或上次清零以来的累计总脉冲（里程计，正转增反转减） */
  int32_t speed_filt_milli; /* 一阶低通滤波后的速度 × 1000（单位：0.001 脉冲/5ms，供高精度 PID 与遥测） */
  int16_t speed_filt;       /* 四舍五入后的整数滤波速度（单位：脉冲/5ms） */
  int16_t speed_raw;        /* 最近 5 拍（5 ms）滑动窗口脉冲总和（滤波前原始速度） */
  int16_t tick_delta;       /* 最近 1 ms 单拍脉冲增量 */
} Motor_EncoderSample;

Motor_Result Motor_Init(void);

/* 由 TIM1 1 ms 更新中断调用：完成双路编码器采样、5拍滑动求和、低通滤波及换向死区倒计时 */
void Motor_Tick1ms(void);

/* 兼容主循环调用（换向倒计时已由 TIM1 1ms 硬件中断准时推进） */
void Motor_Task(void);

/* 输出范围 -1000 至 +1000 千分比；正负代表逻辑方向，零仅将 PWM 归零 */
Motor_Result Motor_SetOutput(Motor_Id id, int16_t permille);
Motor_Result Motor_Stop(Motor_Id id);
void Motor_StopAll(void);
int16_t Motor_GetOutput(Motor_Id id);

/* 当前逻辑方向，+1 正转，-1 反转；停止时保持最近方向 */
int8_t Motor_GetDirection(Motor_Id id);

/* 读取硬件编码器原始 16 位 CNT */
Motor_Result Motor_ReadEncoderCount(Motor_Id id, uint16_t *count);

/* 获取由 1 ms 定时采样维护的一致快照（累计里程、5ms 滑动速度及一阶低通滤波速度） */
Motor_Result Motor_GetEncoderSample(Motor_Id id, Motor_EncoderSample *out);

/* 清零指定电机的累计里程 total_count（不影响正在运行的测速滑动窗口） */
Motor_Result Motor_ResetEncoderTotal(Motor_Id id);

/* 兼容旧接口：读取最近一次 1 ms 采样增量 / 重置累计里程 */
Motor_Result Motor_ReadEncoderDelta(Motor_Id id, int32_t *delta);
Motor_Result Motor_ResetEncoderDelta(Motor_Id id);

const Motor_Binding *Motor_GetBinding(Motor_Id id);

#ifdef __cplusplus
}
#endif

#endif
