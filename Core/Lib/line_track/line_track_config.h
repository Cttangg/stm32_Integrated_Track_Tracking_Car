#ifndef LINE_TRACK_CONFIG_H
#define LINE_TRACK_CONFIG_H

/* 机械与传感基准（手工测量，待实车标定）：
 * - 后轮轮厚 26 mm，外侧距 106 mm，轮距中心距 B = 80 mm。
 * - 后轮轴心到灰度灯排前视距 L = 182.2 mm；灯珠中心间距 10 mm。
 * - 位置内部单位 0.1 mm；bit0 为车头最左，bit7 为车头最右，误差 e > 0 表示黑线偏右。
 * - 速度换算：target_milli = mmps * 3428 / 100（600 mm/s 对应 20568）。
 * - MOTOR_1 为左后轮，MOTOR_2 为右后轮。
 */

#define LINE_TRACK_PERIOD_MS 5U
#define LINE_TRACK_PITCH_01MM 100        /* 灯珠间距 10 mm（单位 0.1 mm） */
#define LINE_TRACK_WIDE_COUNT 5U         /* 连续亮灯 >= 5 视为过宽/交叉 */
#define LINE_TRACK_EDGE_01MM 200         /* 丢线前 |e| >= 20 mm 视为侧边偏出 */
#define LINE_TRACK_LOST_HOLD_01MM 450    /* 侧边丢线时锁存的误差（45 mm） */
#define LINE_TRACK_LOST_TIMEOUT_MS 300U  /* 连续丢线超时停机时间（ms） */
#define LINE_TRACK_WIDE_TIMEOUT_MS 100U  /* 连续过宽超时停机时间（ms） */

/* 线性化模型：s^2 + (2*Kp*L/B)*s + 2*Kp*v/B。
 * Kp = 4 (mm/s)/mm、v = 600 mm/s 时 wn ≈ 7.7 rad/s、阻尼比 ζ ≈ 1.18，
 * 长前视自带几何阻尼，故默认 Kd = 0。
 */
#define LINE_TRACK_KP_MILLI 4000         /* 差速比例：Δv[mm/s] 每 mm 误差 × 1000 */
#define LINE_TRACK_KD_MS 0               /* 差速微分：Δv = Kd[ms]/1000 × de/dt[mm/s] */
#define LINE_TRACK_SLOW_PER_MM 4         /* 大偏差降速：每 mm 误差降低基速 mm/s */
#define LINE_TRACK_BASE_MIN_MMPS 300     /* 降速后的最低基准车速（mm/s） */
#define LINE_TRACK_DV_MAX_MMPS 250       /* 最大单边差速幅值（mm/s） */
#define LINE_TRACK_DV_STEP_MMPS 20       /* 每 5 ms 周期差速最大变化步长（mm/s） */
#define LINE_TRACK_WHEEL_MIN_MMPS 100    /* 单轮最低目标速度：保持正向前馈全量区，禁止零/反转 */
#define LINE_TRACK_CRUISE_MIN_MMPS 200   /* 允许设定的最低巡航车速（mm/s） */
#define LINE_TRACK_CRUISE_MAX_MMPS 800   /* 允许设定的最高巡航车速（mm/s） */
#define LINE_TRACK_RUN_MAX_MS 5000U      /* 测试版板上限时停机上限（ms） */
#define LINE_TRACK_MILLI_PER_MMPS_X100 3428

#endif /* LINE_TRACK_CONFIG_H */
