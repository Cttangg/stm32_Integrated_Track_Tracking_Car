#ifndef IMU_ATTITUDE_CONFIG_H
#define IMU_ATTITUDE_CONFIG_H

/* 用户已确认安装符合厂家规定，保留传感器原始XYZ。
 * 如需另行映射到车身X向前、Y向左、Z向上，索引必须为0..2的排列，
 * 符号和排列组合必须保持右手坐标系。加速度与陀螺仪共用映射。 */
#define IMU_ATTITUDE_AXIS_INDEX {0U, 1U, 2U}
#define IMU_ATTITUDE_AXIS_SIGN {1.0f, 1.0f, 1.0f}
#define IMU_ATTITUDE_CALIBRATION_SAMPLES 500U
#define IMU_ATTITUDE_MAX_GAP_MS 15U
#define IMU_ATTITUDE_STATIC_GYRO_DPS 3.0f
#define IMU_ATTITUDE_STATIC_VARIANCE 0.08f
#define IMU_ATTITUDE_STATIC_ACCEL_VARIANCE 0.002f
#define IMU_ATTITUDE_STATIC_ENC_TOLERANCE 2
/* 连续时间反馈系数，需板上验证；独立零偏估计替代反馈积分。 */
#define IMU_ATTITUDE_KP 1.0f
#define IMU_ATTITUDE_BIAS_TAU_S 30.0f
/* 角速度模超阈值时冻结四元数重力修正，隔绝转圈向心加速度。 */
#define IMU_ATTITUDE_TURN_GATE_DPS 3.0f
/* 仅双轮静止时启用的偏航角速度微死区，行进间自动关闭。 */
#define IMU_ATTITUDE_STATIC_DEADBAND_DPS 0.08f
/* 航向标度因数校准系数（默认 1.0；实车整圈标定后填写 1080/实测值）。 */
#define IMU_ATTITUDE_YAW_SCALE 1.0f

#endif
