#ifndef MOTOR_H
#define MOTOR_H
#include <stdint.h>
#include "motor_port.h"
#ifdef __cplusplus
extern "C" {
#endif
typedef enum { MOTOR_1 = 0, MOTOR_2, MOTOR_COUNT } Motor_Id;
typedef enum { MOTOR_OK = 0, MOTOR_ERR_PARAM = -1, MOTOR_ERR_NOT_READY = -2, MOTOR_ERR_HARDWARE = -3 } Motor_Result;
Motor_Result Motor_Init(void);
/* 主循环推进换向间隔；不做测速或速度闭环。 */
void Motor_Task(void);
/* 输出范围 -1000 至 +1000 千分比；正负代表逻辑方向，零仅将 PWM 归零。 */
Motor_Result Motor_SetOutput(Motor_Id id, int16_t permille);
Motor_Result Motor_Stop(Motor_Id id);
void Motor_StopAll(void);
int16_t Motor_GetOutput(Motor_Id id);
/* 当前逻辑方向，+1 正转，-1 反转；停止时保持最近方向。 */
int8_t Motor_GetDirection(Motor_Id id);
/* 四倍频硬件计数；原始 CNT 不翻转，增量按独立 encoder_sign 归一化。
 * 增量由一个控制环独占消费，后续建议每 500 us 调用一次。
 * 两次读取间实际增量必须小于 32768；不需要逐脉冲或溢出中断。
 */
Motor_Result Motor_ReadEncoderCount(Motor_Id id, uint16_t *count);
Motor_Result Motor_ReadEncoderDelta(Motor_Id id, int32_t *delta);
/* 仅将增量基准移到当前 CNT，不清零正在运行的硬件计数器。 */
Motor_Result Motor_ResetEncoderDelta(Motor_Id id);
/* 集中绑定 PWM、DIR、编码器。 */
const Motor_Binding *Motor_GetBinding(Motor_Id id);
#ifdef __cplusplus
}
#endif
#endif
