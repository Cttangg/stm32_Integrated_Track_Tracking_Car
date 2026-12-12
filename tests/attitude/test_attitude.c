#include "imu_attitude.h"
#include "icm45686.h"
#include "motor.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static Icm45686_Sample input;
static Icm45686_Result sensor_result;
static bool input_pending;
static Motor_SpeedSample wheels[2];
static int16_t outputs[2];
static uint32_t clock_ms;

uint32_t HAL_GetTick(void) { return clock_ms; }
Icm45686_Result Icm45686_GetLatest(Icm45686_Sample *out)
{
  *out = input;
  return sensor_result;
}
Icm45686_Result Icm45686_PopSample(Icm45686_Sample *out)
{
  if (sensor_result != ICM45686_OK)
  {
    return sensor_result;
  }
  if (!input_pending)
  {
    return ICM45686_NO_DATA;
  }
  input_pending = false;
  *out = input;
  return ICM45686_OK;
}
Motor_Result Motor_GetSpeedSample(Motor_Id id, Motor_SpeedSample *out)
{
  *out = wheels[id];
  return MOTOR_OK;
}
int16_t Motor_GetOutput(Motor_Id id) { return outputs[id]; }

static void near(float value, float expected, float tolerance)
{
  if (!isfinite(value) || fabsf(value - expected) > tolerance)
  {
    fprintf(stderr, "actual=%f expected=%f tolerance=%f\n", value, expected, tolerance);
    assert(0);
  }
}

static void reset(void)
{
  memset(&input, 0, sizeof(input));
  memset(wheels, 0, sizeof(wheels));
  memset(outputs, 0, sizeof(outputs));
  clock_ms = 0U;
  sensor_result = ICM45686_OK;
  input_pending = false;
  ImuAttitude_Init();
  assert(!ImuAttitude_IsCalibrated());
}

static void step(float ax, float ay, float az, float gx, float gy, float gz)
{
  float a[3] = {ax, ay, az}, g[3] = {gx, gy, gz};
  for (unsigned i = 0U; i < 3U; ++i)
  {
    input.accel_raw[i] = (int16_t)lroundf(a[i] * 8192.0f);
    input.gyro_raw[i] = (int16_t)lroundf(g[i] * 16.384f);
  }
  clock_ms += 2U;
  input.timestamp_ms = clock_ms;
  input.dt_us = 2000U;
  ++input.sequence;
  input_pending = true;
  ImuAttitude_Task();
}

static ImuAttitude_Sample latest(void)
{
  ImuAttitude_Sample out;
  assert(ImuAttitude_GetLatest(&out));
  assert(out.valid && out.calibrated);
  return out;
}

static void calibrate(float ax, float ay, float az, float bias)
{
  for (unsigned i = 0U; i < 501U; ++i)
  {
    step(ax, ay, az, 0.0f, 0.0f, bias);
  }
  (void)latest();
  assert(ImuAttitude_IsCalibrated());
}

static void test_calibration_and_rotation(void)
{
  reset();
  calibrate(0, 0, 1, 0.5f);
  ImuAttitude_Sample out = latest();
  near(out.yaw_deg, 0, 0.01f);
  near(out.gyro_dps[2], 0, 0.001f);
  assert(out.heading_continuous);
  for (unsigned i = 0U; i < 500U; ++i) step(0, 0, 1, 0, 0, 90.5f);
  out = latest();
  /* 梯形积分：500 Hz 下 500 拍 90 dps 从 0 跃变为 499.5*0.18=89.91°，补 1 拍回 0 为 90°。 */
  near(out.yaw_deg, 89.91f, 0.08f);
  near(out.yaw_rate_dps, 90, 0.08f);
  step(0, 0, 1, 0, 0, 0.5f);
  out = latest();
  near(out.yaw_deg, 90, 0.08f);
  for (unsigned i = 0U; i < 20U; ++i) ImuAttitude_Task();
  near(latest().yaw_deg, out.yaw_deg, 0.00001f);
  for (unsigned i = 0U; i < 1000U; ++i) step(0, 0, 1, 0, 0, -89.5f);
  step(0, 0, 1, 0, 0, 0.5f);
  near(latest().yaw_deg, -90, 0.15f);
  for (unsigned i = 0U; i < 1000U; ++i) step(0, 0, 1, 0, 0, 90.5f);
  step(0, 0, 1, 0, 0, 0.5f);
  near(latest().yaw_deg, 90, 0.2f);
}

static void test_tilt_and_feedback(void)
{
  reset();
  calibrate(0, 0.5f, 0.8660254f, 0);
  near(latest().roll_deg, 30, 0.02f);
  near(latest().pitch_deg, 0, 0.02f);
  reset();
  calibrate(-0.3420201f, 0, 0.9396926f, 0);
  near(latest().pitch_deg, 20, 0.02f);
  reset();
  calibrate(0, 0, 1, 0);
  wheels[0].enabled = 1U; /* 阻止静止零偏窗口干扰融合反馈检查。 */
  for (unsigned i = 0U; i < 5000U; ++i) step(0, 0.5f, 0.8660254f, 0, 0, 0);
  near(latest().roll_deg, 30, 0.05f);
  near(latest().yaw_deg, 0, 0.01f);
  float roll = latest().roll_deg;
  /* 2g的方向变化不应被当成重力修正。 */
  for (unsigned i = 0U; i < 500U; ++i) step(0, 0, 2, 0, 0, 0);
  near(latest().roll_deg, roll, 0.01f);
  reset();
  calibrate(-1, 0, 0, 0);
  assert(!latest().yaw_rate_valid);
}

static void test_stationary_rejection(void)
{
  ImuAttitude_Sample out;
  reset();
  for (unsigned i = 0U; i < 600U; ++i) step(0, 0, 1, 0, 0, 5);
  assert(!ImuAttitude_GetLatest(&out) && !out.calibrated);
  reset();
  outputs[0] = 100;
  for (unsigned i = 0U; i < 600U; ++i) step(0, 0, 1, 0, 0, 0);
  assert(!ImuAttitude_GetLatest(&out));
  outputs[0] = 0;
  for (unsigned i = 0U; i < 600U; ++i)
  {
    ++wheels[0].total_counts;
    step(0, 0, 1, 0, 0, 0);
  }
  assert(!ImuAttitude_GetLatest(&out));
  reset();
  for (unsigned i = 0U; i < 600U; ++i)
  {
    step((i & 1U) ? 0.1f : -0.1f, 0, 0.995f, 0, 0, 0);
  }
  assert(!ImuAttitude_GetLatest(&out));
  /* 清除上一段振动形成的部分窗口，再开始完整静止窗口。 */
  sensor_result = ICM45686_ERROR_IO;
  ImuAttitude_Task();
  sensor_result = ICM45686_OK;
  calibrate(0, 0, 1, 0);
}

static void test_gaps_and_reset(void)
{
  reset();
  calibrate(0, 0, 1, 0);
  input.sequence += 2U;
  step(0, 0, 1, 0, 0, 90);
  ImuAttitude_Sample out;
  assert(!ImuAttitude_GetLatest(&out));
  assert(out.missed_samples == 2U && !out.heading_continuous);
  step(0, 0, 1, 0, 0, 90);
  out = latest();
  near(out.yaw_deg, 0.18f, 0.01f);
  assert(!out.heading_continuous);
  sensor_result = ICM45686_ERROR_IO;
  ImuAttitude_Task();
  assert(!ImuAttitude_GetLatest(&out));
  sensor_result = ICM45686_OK;
  step(0, 0, 1, 0, 0, 0);
  assert(!latest().heading_continuous);
  clock_ms += 60U;
  assert(!ImuAttitude_GetLatest(&out));
  step(0, 0, 1, 0, 0, 90);
  assert(!ImuAttitude_GetLatest(&out));
  input.sequence = 0U; /* 模拟驱动重新初始化。 */
  step(0, 0, 1, 0, 0, 0);
  assert(!ImuAttitude_GetLatest(&out) && !out.calibrated);
  assert(out.missed_samples == 0U);
  calibrate(0, 0, 1, 0);
  assert(latest().heading_continuous);
}

static void test_timer_and_sequence_wrap(void)
{
  reset();
  input.sequence = UINT32_MAX - 200U;
  clock_ms = UINT32_MAX - 1000U;
  calibrate(0, 0, 1, 0);
  assert(latest().missed_samples == 0U);
  assert(latest().heading_continuous);
  for (unsigned i = 0U; i < 500U; ++i) step(0, 0, 1, 0, 0, 90);
  step(0, 0, 1, 0, 0, 0);
  near(latest().yaw_deg, 90, 0.08f);
  assert(!ImuAttitude_GetLatest(NULL));
}

static void turn_90_tilted_with_centripetal(float gx, float gy, float gz)
{
  for (unsigned i = 1U; i <= 25U; ++i)
  {
    float w = 7.2f * (float)i;
    step(gx, gy + 0.25f, gz, w * gx, w * gy, w * gz);
  }
  for (unsigned i = 0U; i < 225U; ++i)
  {
    step(gx, gy + 0.25f, gz, 180.0f * gx, 180.0f * gy, 180.0f * gz);
  }
  for (unsigned i = 1U; i <= 25U; ++i)
  {
    float w = 7.2f * (float)(25U - i);
    step(gx, gy + 0.25f, gz, w * gx, w * gy, w * gz);
  }
}

static void test_tilted_turn_centripetal_isolation(void)
{
  /* 模拟排母插歪（Pitch=8°、Roll=-6°）静止校准，随后带 0.25g 向心加速度整圈旋转 360°。 */
  const float gx = -0.1391731f;
  const float gy = -0.1035085f;
  const float gz = 0.9848477f;
  reset();
  calibrate(gx, gy, gz, 0.0f);
  wheels[0].enabled = 1U;
  turn_90_tilted_with_centripetal(gx, gy, gz);
  near(latest().yaw_deg, 90.0f, 0.08f);
  turn_90_tilted_with_centripetal(gx, gy, gz);
  near(fabsf(latest().yaw_deg), 180.0f, 0.08f);
  turn_90_tilted_with_centripetal(gx, gy, gz);
  near(latest().yaw_deg, -90.0f, 0.08f);
  turn_90_tilted_with_centripetal(gx, gy, gz);
  near(latest().yaw_deg, 0.0f, 0.08f);

  /* 高速旋转（1200 °/s，超过原 ±1000 dps 上限）0.32 s 完成整圈 360°，验证无削顶与高精度。 */
  for (unsigned i = 1U; i <= 10U; ++i)
  {
    float w = 120.0f * (float)i;
    step(gx, gy + 0.35f, gz, w * gx, w * gy, w * gz);
  }
  for (unsigned i = 0U; i < 140U; ++i)
  {
    step(gx, gy + 0.35f, gz, 1200.0f * gx, 1200.0f * gy, 1200.0f * gz);
  }
  for (unsigned i = 1U; i <= 10U; ++i)
  {
    float w = 120.0f * (float)(10U - i);
    step(gx, gy + 0.35f, gz, w * gx, w * gy, w * gz);
  }
  near(latest().yaw_deg, 0.0f, 0.1f);
}

static void test_static_deadband_with_encoder(void)
{
  reset();
  calibrate(0, 0, 1, 0);
  /* 双轮静止时 1 LSB (1/16.384 = 0.061035 dps) 残余微漂应被 0.08 dps 死区锁零。 */
  for (unsigned i = 0U; i < 500U; ++i) step(0, 0, 1, 0, 0, 0.06f);
  near(latest().yaw_deg, 0.0f, 0.001f);
  /* 车轮运动时死区关闭，1 LSB (1/16.384 = 0.061035 dps) 应完整积分。 */
  wheels[0].enabled = 1U;
  for (unsigned i = 0U; i < 500U; ++i) step(0, 0, 1, 0, 0, 0.06f);
  step(0, 0, 1, 0, 0, 0.0f);
  near(latest().yaw_deg, 1.0f / 16.384f, 0.002f);
}

int main(void)
{
  setbuf(stdout, NULL);
  puts("校准与正反旋转");
  test_calibration_and_rotation();
  puts("倾角初始化与单轴重力反馈");
  test_tilt_and_feedback();
  puts("非静止校准拒绝");
  test_stationary_rejection();
  puts("漏帧、错误与重新初始化");
  test_gaps_and_reset();
  puts("时标与序号回绕");
  test_timer_and_sequence_wrap();
  puts("排母倾角与转圈向心加速度隔离");
  test_tilted_turn_centripetal_isolation();
  puts("编码器联锁静止微死区");
  test_static_deadband_with_encoder();
  puts("姿态解算主机测试通过");
  return 0;
}
