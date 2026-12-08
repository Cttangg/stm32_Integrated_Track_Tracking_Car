#ifndef MOTOR_CONFIG_H
#define MOTOR_CONFIG_H

#define MOTOR_PWM_FREQUENCY_HZ         20000U
/* 逻辑正转对应的 DIR 电平，可独立配置；不代表已确定车辆前进方向。 */
#define MOTOR1_FORWARD_DIR_HIGH        1U
#define MOTOR2_FORWARD_DIR_HIGH        1U
/* 反向前先归零 PWM 等待的毫秒数（由 TIM1 1ms 节拍推进）。 */
#define MOTOR_REVERSE_WAIT_MS          2U
/* 每个编码器独立校准计数符号，与 DIR 电平配置无关。 */
#define MOTOR1_ENCODER_SIGN            1
#define MOTOR2_ENCODER_SIGN            1
#define MOTOR_ENCODER_FILTER           4U

/* 方案 A：TIM1 1 ms (1000 Hz) 定时采样 + 5 拍滑动窗口求和（等效 5 ms 测速窗） */
#define MOTOR_SAMPLE_HZ                1000U
#define MOTOR_SPEED_WINDOW_TICKS       5U
/* 一阶低通滤波新值权重（千分比 1..1000）：700 即 0.7×新值 + 0.3×旧值，1000 为直通不滤波 */
#define MOTOR_SPEED_LPF_ALPHA_PERMILLE 700

_Static_assert((MOTOR1_ENCODER_SIGN == 1 || MOTOR1_ENCODER_SIGN == -1) &&
               (MOTOR2_ENCODER_SIGN == 1 || MOTOR2_ENCODER_SIGN == -1),
               "Invalid encoder sign");
_Static_assert(MOTOR_SPEED_WINDOW_TICKS >= 1U && MOTOR_SPEED_WINDOW_TICKS <= 32U,
               "Invalid speed window ticks");
_Static_assert(MOTOR_SPEED_LPF_ALPHA_PERMILLE >= 1 && MOTOR_SPEED_LPF_ALPHA_PERMILLE <= 1000,
               "Invalid speed LPF alpha");

#endif
