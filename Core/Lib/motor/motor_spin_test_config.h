#ifndef MOTOR_SPIN_TEST_CONFIG_H
#define MOTOR_SPIN_TEST_CONFIG_H
/* 时间由TIM1的1 ms控制节拍推进，不依赖串口或主循环。 */
#define SPIN_STOP_SPEED_MILLI 171 /* 约5 mm/s。 */
#define SPIN_STOP_STABLE_MS 200U
#define SPIN_STOP_TIMEOUT_MS 1500U
#define SPIN_BASE_STABLE_MS 150U
#define SPIN_BASE_TIMEOUT_MS 3000U
/* 蓝牙仅在停车后回放50帧/s，与板上1 ms采样周期无关。 */
#define SPIN_REPLAY_PERIOD_MS 20U
#define SPIN_WRONG_SPEED_MILLI 342 /* 约10 mm/s，持续20 ms即中止。 */
#define SPIN_WRONG_TIMEOUT_MS 20U
/* 两轮速度和超过20 mm/s或目标的20%，持续100 ms即中止。 */
#define SPIN_IMBALANCE_MIN_MILLI 685
#define SPIN_IMBALANCE_TIMEOUT_MS 100U
#endif
