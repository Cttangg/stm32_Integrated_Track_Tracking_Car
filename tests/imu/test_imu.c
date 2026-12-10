/* 使用真实封装和厂家核心驱动，模拟寄存器传输；不模拟 SPI 电气时序。 */
#include "main.h"
#include "icm45686.h"
#include "inv_imu_driver.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

TestDwt test_dwt;
uint32_t test_primask;
static uint32_t now;
static uint8_t regs[256];
static int fail_reg = -1;

uint32_t HAL_GetTick(void) { return now; }
int Icm45686Port_Init(void) { return 0; }
void Icm45686Port_SleepUs(uint32_t us) { now += us / 1000U; }
int Icm45686Port_ReadReg(uint8_t reg, uint8_t *buf, uint32_t len)
{
  memset(buf, 0, len);
  if (reg == fail_reg) { return -1; }
  assert((uint32_t)reg + len <= sizeof(regs));
  memcpy(buf, &regs[reg], len);
  return 0;
}
int Icm45686Port_WriteReg(uint8_t reg, const uint8_t *buf, uint32_t len)
{
  if (reg == fail_reg) { return -1; }
  assert((uint32_t)reg + len <= sizeof(regs));
  memcpy(&regs[reg], buf, len);
  return 0;
}

static void ticks(unsigned count)
{
  while (count-- != 0U)
  {
    now++;
    Icm45686_Tick1ms();
  }
}

static void sample_data(int16_t ax, int16_t gy)
{
  const int16_t values[] = {ax, -8192, 8192, 32767, gy, -32767, 128};
  memcpy(&regs[ACCEL_DATA_X1_UI], values, sizeof(values));
  regs[INT1_STATUS0] = 0x04U;
}

int main(void)
{
  Icm45686_Sample sample, previous;
  Icm45686_Status status;
  memset(&sample, 0x5A, sizeof(sample));
  previous = sample;
  assert(Icm45686_GetLatest(&sample) == ICM45686_ERROR_NOT_READY);
  assert(memcmp(&sample, &previous, sizeof(sample)) == 0);
  assert(Icm45686_GetLatest(NULL) == ICM45686_ERROR_PARAM);

  /* 错误器件标识不能启动采样。 */
  assert(Icm45686_Init() == ICM45686_ERROR_ID);
  ticks(10);
  Icm45686_GetStatus(&status);
  assert(!status.initialized && status.sample_count == 0U);
  regs[WHO_AM_I] = INV_IMU_WHOAMI;
  regs[INT1_STATUS0] = 0x80U;
  assert(Icm45686_Init() == ICM45686_OK);
  assert(Icm45686_GetLatest(&sample) == ICM45686_NO_DATA);

  /* 未就绪时不发布；4 个节拍不采集，第 5 个采集。 */
  regs[INT1_STATUS0] = 0U;
  ticks(5);
  Icm45686_GetStatus(&status);
  assert(status.sample_count == 0U);
  sample_data(16384, -16384);
  ticks(4);
  assert(Icm45686_GetLatest(&sample) == ICM45686_NO_DATA);
  ticks(1);
  assert(Icm45686_GetLatest(&sample) == ICM45686_OK);
  assert(sample.sequence == 1U && sample.timestamp_ms == now);
  assert(sample.accel_mg[0] == 2000 && sample.accel_mg[1] == -1000);
  assert(sample.gyro_mdps[0] == 999969 && sample.gyro_mdps[1] == -500000);
  assert(sample.gyro_mdps[2] == -999969 && sample.temperature_mdegc == 26000);
  assert(test_primask == 0U);
  test_primask = 1U;
  assert(Icm45686_GetLatest(&sample) == ICM45686_OK);
  assert(test_primask == 1U);
  test_primask = 0U;

  /* SPI 读失败不发布部分数据，也不覆盖调用者快照；恢复后再发布。 */
  previous = sample;
  fail_reg = ACCEL_DATA_X1_UI;
  ticks(5);
  assert(Icm45686_GetLatest(&sample) == ICM45686_ERROR_IO);
  assert(memcmp(&sample, &previous, sizeof(sample)) == 0);
  Icm45686_GetStatus(&status);
  assert(status.read_errors == 1U && status.sample_count == 1U);
  fail_reg = -1;
  ticks(5);
  assert(Icm45686_GetLatest(&sample) == ICM45686_OK && sample.sequence == 2U);

  /* 流式采集中第 5 拍 DRDY=0、第 6 拍 DRDY=1 时，应在第 6 拍立即补读成功并在新相位 +5 ms 正常采集。 */
  regs[INT1_STATUS0] = 0U;
  ticks(5);
  assert(Icm45686_GetLatest(&sample) == ICM45686_OK && sample.sequence == 2U);
  sample_data(8192, 0);
  ticks(1);
  assert(Icm45686_GetLatest(&sample) == ICM45686_OK && sample.sequence == 3U);
  assert(sample.timestamp_ms == now);
  ticks(4);
  assert(Icm45686_GetLatest(&sample) == ICM45686_OK && sample.sequence == 3U);
  ticks(1);
  assert(Icm45686_GetLatest(&sample) == ICM45686_OK && sample.sequence == 4U);

  /* 无新样本时保持序号；50 ms 后旧样本不可当成实时数据。 */
  regs[INT1_STATUS0] = 0U;
  ticks(51);
  assert(Icm45686_GetLatest(&sample) == ICM45686_ERROR_STALE);
  Icm45686_GetStatus(&status);
  assert(status.sample_count == 4U);
  sample_data(-32768, 0);
  ticks(5);
  assert(Icm45686_GetLatest(&sample) == ICM45686_NO_DATA);
  Icm45686_GetStatus(&status);
  assert(status.sample_count == 4U);

  /* 毫秒计数回绕不影响新鲜度判断。 */
  now = UINT32_MAX - 8U;
  sample_data(0, 0);
  ticks(5);
  assert(Icm45686_GetLatest(&sample) == ICM45686_OK);
  regs[INT1_STATUS0] = 0U;
  ticks(10);
  assert(Icm45686_GetLatest(&sample) == ICM45686_OK);
  ticks(41);
  assert(Icm45686_GetLatest(&sample) == ICM45686_ERROR_STALE);

  /* 配置写失败后禁止中断采样，不能带错误配置继续工作。 */
  regs[INT1_STATUS0] = 0x80U;
  fail_reg = ACCEL_CONFIG0;
  assert(Icm45686_Init() == ICM45686_ERROR_IO);
  ticks(10);
  Icm45686_GetStatus(&status);
  assert(!status.initialized && status.sample_count == 0U);
  puts("PASS: IMU cadence, conversion, failures, freshness and tick wrap");
  return 0;
}
