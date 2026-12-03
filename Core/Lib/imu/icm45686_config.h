#ifndef ICM45686_CONFIG_H
#define ICM45686_CONFIG_H

/* 200 Hz ODR 对应 5 ms 采样；修改周期时应同步调整驱动中的 ODR。 */
#define ICM45686_SAMPLE_PERIOD_MS 5U
#define ICM45686_SAMPLE_MAX_AGE_MS 50U
/* 整个 SPI 事务的超时，包含高优先级中断抢占时间。 */
#define ICM45686_SPI_TIMEOUT_US 1000U

#endif
