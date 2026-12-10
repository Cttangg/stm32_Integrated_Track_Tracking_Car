#ifndef HEADING_HOLD_CONFIG_H
#define HEADING_HOLD_CONFIG_H

/* 独立陀螺仪航向闭环参数（基于 200 Hz IMU 姿态解算，与灰度外环互斥）。 */
#define HEADING_PERIOD_MS 5U          /* 外环控制周期（ms），与 200 Hz IMU 对齐 */
#define HEADING_YAW_SIGN 1            /* 实车核对：逆时针转车头 yaw 应增大，否则改 -1 */
#define HEADING_KP_MILLI 8000         /* 航向比例：ω_cmd[°/s] = 8.0 × e[°] */
#define HEADING_KD_MILLI 200          /* 角速度阻尼：0.2 × ω_z[°/s] */
#define HEADING_SLOW_PER_DEG 10       /* 大航向误差降速：每度误差降低基速（mm/s） */

#endif /* HEADING_HOLD_CONFIG_H */
