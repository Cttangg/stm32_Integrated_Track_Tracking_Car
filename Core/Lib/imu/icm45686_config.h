#ifndef ICM45686_CONFIG_H
#define ICM45686_CONFIG_H

/* 800 Hz ODR + 100 Hz 硬件低通，配合 2 ms（500 Hz）采样，消除快转差拍与漏帧。 */
#define ICM45686_SAMPLE_PERIOD_MS 2U
#define ICM45686_FIFO_CAPACITY 4U
#define ICM45686_DWT_CYCLES_PER_US 72U
#define ICM45686_SAMPLE_MAX_AGE_MS 50U
/* 整个 SPI 事务的超时，包含高优先级中断抢占时间。 */
#define ICM45686_SPI_TIMEOUT_US 1000U

#endif
