#ifndef MOTOR_CONFIG_H
#define MOTOR_CONFIG_H
#define MOTOR_PWM_FREQUENCY_HZ 20000U
/* 逻辑正转对应的 DIR 电平，可独立配置；不代表已确定车辆前进方向。 */
#define MOTOR1_FORWARD_DIR_HIGH 1U
#define MOTOR2_FORWARD_DIR_HIGH 1U
/* 反向前先归零 PWM；2 ms 截止时间保证至少等待一个完整毫秒。 */
#define MOTOR_REVERSE_WAIT_MS 2U
/* 每个编码器独立校准计数符号，与 DIR 电平配置无关。 */
#define MOTOR1_ENCODER_SIGN 1
#define MOTOR2_ENCODER_SIGN 1
#define MOTOR_ENCODER_FILTER 4U
#define MOTOR_SAMPLE_HZ 2000U
#define MOTOR_SPEED_WINDOW_TICKS 4U
#define MOTOR_CONTROL_DIVIDER 2U
#define MOTOR_CONTROL_HZ (MOTOR_SAMPLE_HZ / MOTOR_CONTROL_DIVIDER)
#define MOTOR_DISPLAY_WINDOW_TICKS 40U
#define MOTOR_SPEED_TARGET_MAX_MILLI 100000
/* 仅为待整定初值，闭环默认关闭；Kp=100，Ki=1000/s，Kd=0。 */
#define MOTOR_SPEED_KP_MILLI 100000
#define MOTOR_SPEED_KI_MILLI 1000000
_Static_assert((MOTOR1_ENCODER_SIGN == 1 || MOTOR1_ENCODER_SIGN == -1) &&
               (MOTOR2_ENCODER_SIGN == 1 || MOTOR2_ENCODER_SIGN == -1), "Invalid encoder sign");
_Static_assert(MOTOR_CONTROL_DIVIDER > 0U && MOTOR_CONTROL_DIVIDER <= 255U &&
               MOTOR_SAMPLE_HZ % MOTOR_CONTROL_DIVIDER == 0U &&
               MOTOR_CONTROL_HZ <= 2000U, "Invalid control period");
_Static_assert(MOTOR_SPEED_WINDOW_TICKS > 0U && MOTOR_SPEED_WINDOW_TICKS <= 32U &&
               MOTOR_DISPLAY_WINDOW_TICKS > 0U && MOTOR_DISPLAY_WINDOW_TICKS <= 255U,
               "Invalid encoder windows");
#endif
