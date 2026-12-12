#include "icm45686.h"
#include "icm45686_config.h"
#include "icm45686_port.h"
#include "inv_imu_driver.h"
#include "main.h"
#include <limits.h>
#include <string.h>

_Static_assert(sizeof(inv_imu_sensor_data_t) == 14U, "Unexpected IMU register layout");
_Static_assert(sizeof(int1_status0_t) == 1U, "Unexpected IMU status layout");

static inv_imu_device_t g_device;
static Icm45686_Sample g_sample;
static Icm45686_Sample g_fifo[ICM45686_FIFO_CAPACITY];
static Icm45686_Status g_status;
static volatile uint8_t g_enabled;
static uint8_t g_divider;
static uint8_t g_retry;
static uint8_t g_sample_valid;
static uint8_t g_fifo_head;
static uint8_t g_fifo_tail;
static uint8_t g_fifo_count;
static uint8_t g_have_cy;
static uint32_t g_last_cy;

static Icm45686_Result init_failed(int result)
{
  g_status.vendor_result = result;
  g_status.last_result = ICM45686_ERROR_IO;
  return ICM45686_ERROR_IO;
}

#define IMU_CHECK(call) do { int rc = (call); if (rc != 0) { return init_failed(rc); } } while (0)

Icm45686_Result Icm45686_Init(void)
{
  drive_config0_t slew = {0};
  inv_imu_int_state_t interrupts = {0};
  inv_imu_int_pin_config_t pin = {0};
  uint32_t key;

  if (__get_IPSR() != 0U || __get_PRIMASK() != 0U)
  {
    return ICM45686_ERROR_NOT_READY;
  }

  /* 先停止采样，允许前台显式重新初始化，不与 SysTick 的设备访问交叉。 */
  key = __get_PRIMASK();
  __disable_irq();
  g_enabled = 0U;
  __set_PRIMASK(key);

  memset(&g_device, 0, sizeof(g_device));
  memset(&g_status, 0, sizeof(g_status));
  memset(&g_sample, 0, sizeof(g_sample));
  g_sample_valid = 0U;
  g_divider = 0U;
  g_retry = 0U;
  g_fifo_head = 0U;
  g_fifo_tail = 0U;
  g_fifo_count = 0U;
  g_have_cy = 0U;
  g_last_cy = 0U;

  IMU_CHECK(Icm45686Port_Init());
  g_device.transport.read_reg = Icm45686Port_ReadReg;
  g_device.transport.write_reg = Icm45686Port_WriteReg;
  g_device.transport.sleep_us = Icm45686Port_SleepUs;
  g_device.transport.serif_type = UI_SPI4;

  Icm45686Port_SleepUs(3000U);
  IMU_CHECK(inv_imu_get_who_am_i(&g_device, &g_status.who_am_i));
  if (g_status.who_am_i != INV_IMU_WHOAMI)
  {
    g_status.last_result = ICM45686_ERROR_ID;
    return ICM45686_ERROR_ID;
  }

  slew.pads_spi_slew = DRIVE_CONFIG0_PADS_SPI_SLEW_TYP_10NS;
  IMU_CHECK(inv_imu_write_reg(&g_device, DRIVE_CONFIG0, 1U, (uint8_t *)&slew));
  Icm45686Port_SleepUs(2U);
  IMU_CHECK(inv_imu_soft_reset(&g_device));
  IMU_CHECK(inv_imu_set_accel_fsr(&g_device, ACCEL_CONFIG0_ACCEL_UI_FS_SEL_4_G));
  IMU_CHECK(inv_imu_set_gyro_fsr(&g_device, GYRO_CONFIG0_GYRO_UI_FS_SEL_2000_DPS));
  IMU_CHECK(inv_imu_set_accel_frequency(&g_device, ACCEL_CONFIG0_ACCEL_ODR_800_HZ));
  IMU_CHECK(inv_imu_set_gyro_frequency(&g_device, GYRO_CONFIG0_GYRO_ODR_800_HZ));
  IMU_CHECK(inv_imu_set_accel_ln_bw(&g_device, IPREG_SYS2_REG_131_ACCEL_UI_LPFBW_DIV_8));
  IMU_CHECK(inv_imu_set_gyro_ln_bw(&g_device, IPREG_SYS1_REG_172_GYRO_UI_LPFBW_DIV_8));

  /* 仅轮询器件内部 DRDY 状态，不依赖 MCU EXTI 接线。 */
  pin.int_polarity = INTX_CONFIG2_INTX_POLARITY_HIGH;
  pin.int_mode = INTX_CONFIG2_INTX_MODE_PULSE;
  pin.int_drive = INTX_CONFIG2_INTX_DRIVE_PP;
  IMU_CHECK(inv_imu_set_pin_config_int(&g_device, INV_IMU_INT1, &pin));
  interrupts.INV_UI_DRDY = INV_IMU_ENABLE;
  IMU_CHECK(inv_imu_set_config_int(&g_device, INV_IMU_INT1, &interrupts));
  IMU_CHECK(inv_imu_set_accel_mode(&g_device, PWR_MGMT0_ACCEL_MODE_LN));
  IMU_CHECK(inv_imu_set_gyro_mode(&g_device, PWR_MGMT0_GYRO_MODE_LN));
  Icm45686Port_SleepUs(GYR_STARTUP_TIME_US);

  g_status.initialized = true;
  g_status.last_result = ICM45686_NO_DATA;
  __DMB();
  g_enabled = 1U;
  return ICM45686_OK;
}

static bool capture(void)
{
  int1_status0_t ready;
  inv_imu_sensor_data_t raw;
  int rc = inv_imu_read_reg(&g_device, INT1_STATUS0, 1U, (uint8_t *)&ready);

  if (rc == 0 && !ready.int1_status_drdy)
  {
    g_status.last_result = ICM45686_NO_DATA;
    return false;
  }
  if (rc == 0)
  {
    rc = inv_imu_get_register_data(&g_device, &raw);
  }
  g_status.vendor_result = rc;
  if (rc != 0)
  {
    g_sample_valid = 0U;
    g_have_cy = 0U;
    g_status.read_errors++;
    g_status.last_result = ICM45686_ERROR_IO;
    return true;
  }

  if (raw.accel_data[0] == INT16_MIN || raw.accel_data[1] == INT16_MIN ||
      raw.accel_data[2] == INT16_MIN || raw.gyro_data[0] == INT16_MIN ||
      raw.gyro_data[1] == INT16_MIN || raw.gyro_data[2] == INT16_MIN)
  {
    g_sample_valid = 0U;
    g_have_cy = 0U;
    g_status.last_result = ICM45686_NO_DATA;
    return true;
  }

  for (uint32_t i = 0U; i < 3U; i++)
  {
    int32_t a = raw.accel_data[i];
    int32_t g = raw.gyro_data[i];
    g_sample.accel_raw[i] = (int16_t)a;
    g_sample.gyro_raw[i] = (int16_t)g;
    /* ±4g: 4000/32768 == 125/1024；±2000dps: 2000000/32768 == 15625/256 */
    g_sample.accel_mg[i] = (a * 125) / 1024;
    g_sample.gyro_mdps[i] = (g * 15625) / 256;
  }
  g_sample.temperature_raw = raw.temp_data;
  /* 1000/128 == 125/16 */
  g_sample.temperature_mdegc = 25000 + ((int32_t)raw.temp_data * 125) / 16;
  g_sample.timestamp_ms = HAL_GetTick();
  uint32_t cy = DWT->CYCCNT;
  uint32_t dt_us = 0U;
  if (g_have_cy != 0U)
  {
    uint32_t d = (cy - g_last_cy) / ICM45686_DWT_CYCLES_PER_US;
    if (d > 0U && d <= ICM45686_SAMPLE_MAX_AGE_MS * 1000U)
    {
      dt_us = d;
    }
  }
  g_last_cy = cy;
  g_have_cy = 1U;
  g_sample.dt_us = dt_us;
  g_sample.sequence = ++g_status.sample_count;
  g_status.last_result = ICM45686_OK;
  g_sample_valid = 1U;

  g_fifo[g_fifo_head] = g_sample;
  g_fifo_head = (uint8_t)((g_fifo_head + 1U) % ICM45686_FIFO_CAPACITY);
  if (g_fifo_count < ICM45686_FIFO_CAPACITY)
  {
    g_fifo_count++;
  }
  else
  {
    g_fifo_tail = g_fifo_head;
  }
  return true;
}

void Icm45686_Tick1ms(void)
{
  uint32_t start, elapsed;

  if (!g_enabled || ++g_divider < ICM45686_SAMPLE_PERIOD_MS)
  {
    return;
  }

  start = DWT->CYCCNT;
  bool done = capture();
  elapsed = DWT->CYCCNT - start;
  g_status.last_capture_cycles = elapsed;
  if (elapsed > g_status.max_capture_cycles)
  {
    g_status.max_capture_cycles = elapsed;
  }

  if (!done && g_sample_valid != 0U && g_retry == 0U)
  {
    /* 已在连续采样中首次遇到器件内部 200 Hz 时钟慢半拍：1 ms 后补读一次。 */
    g_retry = 1U;
    g_divider = ICM45686_SAMPLE_PERIOD_MS - 1U;
  }
  else
  {
    /* 若 1 ms 补读仍无数据，回退到原 5 ms 网格（置 1，4 拍后到第 10 ms）。 */
    g_divider = (!done && g_retry != 0U) ? 1U : 0U;
    g_retry = 0U;
  }
}

Icm45686_Result Icm45686_GetLatest(Icm45686_Sample *out)
{
  Icm45686_Result result;
  uint32_t key;

  if (out == NULL)
  {
    return ICM45686_ERROR_PARAM;
  }
  key = __get_PRIMASK();
  __disable_irq();
  if (!g_status.initialized)
  {
    result = ICM45686_ERROR_NOT_READY;
  }
  else if (!g_sample_valid)
  {
    result = (g_status.last_result == ICM45686_ERROR_IO) ?
        ICM45686_ERROR_IO : ICM45686_NO_DATA;
  }
  else if ((uint32_t)(HAL_GetTick() - g_sample.timestamp_ms) > ICM45686_SAMPLE_MAX_AGE_MS)
  {
    result = ICM45686_ERROR_STALE;
  }
  else
  {
    *out = g_sample;
    result = ICM45686_OK;
  }
  __set_PRIMASK(key);
  return result;
}

Icm45686_Result Icm45686_PopSample(Icm45686_Sample *out)
{
  Icm45686_Result result;
  uint32_t key;

  if (out == NULL)
  {
    return ICM45686_ERROR_PARAM;
  }
  key = __get_PRIMASK();
  __disable_irq();
  if (!g_status.initialized)
  {
    result = ICM45686_ERROR_NOT_READY;
  }
  else if (g_fifo_count > 0U)
  {
    Icm45686_Sample item = g_fifo[g_fifo_tail];
    g_fifo_tail = (uint8_t)((g_fifo_tail + 1U) % ICM45686_FIFO_CAPACITY);
    g_fifo_count--;
    if ((uint32_t)(HAL_GetTick() - item.timestamp_ms) > ICM45686_SAMPLE_MAX_AGE_MS)
    {
      result = ICM45686_ERROR_STALE;
    }
    else
    {
      *out = item;
      result = ICM45686_OK;
    }
  }
  else if (!g_sample_valid)
  {
    result = (g_status.last_result == ICM45686_ERROR_IO) ?
        ICM45686_ERROR_IO : ICM45686_NO_DATA;
  }
  else if ((uint32_t)(HAL_GetTick() - g_sample.timestamp_ms) > ICM45686_SAMPLE_MAX_AGE_MS)
  {
    result = ICM45686_ERROR_STALE;
  }
  else
  {
    result = ICM45686_NO_DATA;
  }
  __set_PRIMASK(key);
  return result;
}

void Icm45686_GetStatus(Icm45686_Status *out)
{
  uint32_t key;
  if (out == NULL)
  {
    return;
  }
  key = __get_PRIMASK();
  __disable_irq();
  *out = g_status;
  __set_PRIMASK(key);
}
