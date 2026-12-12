#ifndef ICM45686_H
#define ICM45686_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
  ICM45686_OK = 0,
  ICM45686_NO_DATA = 1,
  ICM45686_ERROR_PARAM = -1,
  ICM45686_ERROR_NOT_READY = -2,
  ICM45686_ERROR_IO = -3,
  ICM45686_ERROR_ID = -4,
  ICM45686_ERROR_STALE = -5
} Icm45686_Result;

typedef struct
{
  int16_t accel_raw[3];
  int16_t gyro_raw[3];
  int16_t temperature_raw;
  int32_t accel_mg[3];
  int32_t gyro_mdps[3];
  int32_t temperature_mdegc;
  uint32_t timestamp_ms;
  uint32_t dt_us;
  uint32_t sequence;
} Icm45686_Sample;

typedef struct
{
  bool initialized;
  uint8_t who_am_i;
  Icm45686_Result last_result;
  int vendor_result;
  uint32_t sample_count;
  uint32_t read_errors;
  uint32_t last_capture_cycles;
  uint32_t max_capture_cycles;
} Icm45686_Status;

/* 在 HAL、SPI2 初始化后从主循环调用，初始化期间阻塞约 70 ms 以上。 */
Icm45686_Result Icm45686_Init(void);
/* SysTick 中 HAL_IncTick() 后调用；每 2 ms 在当前中断内直接读 SPI。 */
void Icm45686_Tick1ms(void);
/* 主循环获取最新一致快照（不消费队列），错误/过期时不修改 out；保持器件原始 XYZ 轴方向。 */
Icm45686_Result Icm45686_GetLatest(Icm45686_Sample *out);
/* 主循环按 FIFO 顺序弹出未消费样本（防前台偶发忙时漏帧）；无新样本返回 ICM45686_NO_DATA。 */
Icm45686_Result Icm45686_PopSample(Icm45686_Sample *out);
void Icm45686_GetStatus(Icm45686_Status *out);

#ifdef __cplusplus
}
#endif

#endif
