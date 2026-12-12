#include "imu_attitude.h"
#include "imu_attitude_config.h"
#include "icm45686.h"
#include "icm45686_config.h"
#include "motor.h"
#include "main.h"
#include <math.h>
#include <string.h>

#define RAD_PER_DEG 0.01745329252f
#define DEG_PER_RAD 57.29577951f
#define ACCEL_INV_LSB (1.0f / 8192.0f)
#define GYRO_INV_LSB (1.0f / 16.384f)

static const uint8_t g_axis[3] = IMU_ATTITUDE_AXIS_INDEX;
static const float g_sign[3] = IMU_ATTITUDE_AXIS_SIGN;
static float g_v[3];
static float g_grav[3];
static float g_yaw_deg;
static float g_prev_yaw_rate;
static float g_bias[3], g_mean[3], g_m2[3];
static float g_accel_mean[3], g_accel_m2[3];
static int64_t g_counts[2];
static uint32_t g_sequence, g_time, g_window_ms;
static uint16_t g_window_count;
static bool g_have_sample, g_have_counts, g_have_prev_rate, g_angles_dirty;
static ImuAttitude_Sample g_output;

static void reset_window(void)
{
  g_window_count = 0U;
  g_window_ms = 0U;
  memset(g_mean, 0, sizeof(g_mean));
  memset(g_m2, 0, sizeof(g_m2));
  memset(g_accel_mean, 0, sizeof(g_accel_mean));
  memset(g_accel_m2, 0, sizeof(g_accel_m2));
}

void ImuAttitude_Init(void)
{
  memset(&g_output, 0, sizeof(g_output));
  memset(g_bias, 0, sizeof(g_bias));
  memset(g_v, 0, sizeof(g_v));
  memset(g_grav, 0, sizeof(g_grav));
  g_v[2] = 1.0f;
  g_grav[2] = 1.0f;
  g_yaw_deg = 0.0f;
  g_prev_yaw_rate = 0.0f;
  g_have_sample = false;
  g_have_counts = false;
  g_have_prev_rate = false;
  g_angles_dirty = true;
  reset_window();
}

static bool wheels_stopped(void)
{
  bool stopped = g_have_counts;
  for (unsigned i = 0U; i < 2U; ++i)
  {
    Motor_SpeedSample wheel;
    if (Motor_GetSpeedSample((Motor_Id)i, &wheel) != MOTOR_OK)
    {
      g_have_counts = false;
      return false;
    }
    int64_t diff = wheel.total_counts - g_counts[i];
    if (diff < 0)
    {
      diff = -diff;
    }
    if (!g_have_counts || diff > IMU_ATTITUDE_STATIC_ENC_TOLERANCE ||
        wheel.enabled || wheel.target_milli != 0 || Motor_GetOutput((Motor_Id)i) != 0)
    {
      stopped = false;
      g_counts[i] = wheel.total_counts;
    }
  }
  g_have_counts = true;
  return stopped;
}

static void map_gyro(const Icm45686_Sample *sample, float out[3])
{
  for (unsigned i = 0U; i < 3U; ++i)
  {
    out[i] = (float)sample->gyro_raw[g_axis[i]] * g_sign[i] * GYRO_INV_LSB;
  }
}

static void set_unit_vec(float dst[3], const float src[3])
{
  float norm = sqrtf(src[0]*src[0] + src[1]*src[1] + src[2]*src[2]);
  if (norm > 0.1f)
  {
    float inv = 1.0f / norm;
    dst[0] = src[0] * inv;
    dst[1] = src[1] * inv;
    dst[2] = src[2] * inv;
  }
}

static bool static_window(const float gyro[3], const float accel[3], uint32_t elapsed_ms)
{
  ++g_window_count;
  g_window_ms += elapsed_ms;
  float inv_n = 1.0f / (float)g_window_count;
  for (unsigned i = 0U; i < 3U; ++i)
  {
    float delta = gyro[i] - g_mean[i];
    g_mean[i] += delta * inv_n;
    g_m2[i] += delta * (gyro[i] - g_mean[i]);
    delta = accel[i] - g_accel_mean[i];
    g_accel_mean[i] += delta * inv_n;
    g_accel_m2[i] += delta * (accel[i] - g_accel_mean[i]);
  }
  if (g_window_count < IMU_ATTITUDE_CALIBRATION_SAMPLES)
  {
    return false;
  }
  float inv_nm1 = 1.0f / (float)(g_window_count - 1U);
  for (unsigned i = 0U; i < 3U; ++i)
  {
    if (g_m2[i] * inv_nm1 > IMU_ATTITUDE_STATIC_VARIANCE ||
        g_accel_m2[i] * inv_nm1 > IMU_ATTITUDE_STATIC_ACCEL_VARIANCE)
    {
      reset_window();
      return false;
    }
  }
  return true;
}

static float project_yaw_rate(const float gyro[3], bool stationary)
{
  /* 将去零偏三轴角速度投影到静止锁定的单位铅垂轴，运行中与动态加速度完全隔离。 */
  float rate = (gyro[0] * g_grav[0] + gyro[1] * g_grav[1] + gyro[2] * g_grav[2]) *
               IMU_ATTITUDE_YAW_SCALE;
  if (stationary && fabsf(rate) < IMU_ATTITUDE_STATIC_DEADBAND_DPS)
  {
    rate = 0.0f;
  }
  return rate;
}

static float wrap_deg(float deg)
{
  while (deg >= 180.0f)
  {
    deg -= 360.0f;
  }
  while (deg < -180.0f)
  {
    deg += 360.0f;
  }
  return deg;
}

static void update_up_vector(const float a[3], float a2, const float gyro[3], float dt)
{
  float wx = gyro[0] * RAD_PER_DEG;
  float wy = gyro[1] * RAD_PER_DEG;
  float wz = gyro[2] * RAD_PER_DEG;
  float gyro_sq = gyro[0]*gyro[0] + gyro[1]*gyro[1] + gyro[2]*gyro[2];

  /* 0.9..1.1g 全权重，至 0.8/1.2g 线性降为零；转向或模长越界时直接跳过 sqrtf 并冻结重力修正。 */
  if (gyro_sq <= IMU_ATTITUDE_TURN_GATE_DPS * IMU_ATTITUDE_TURN_GATE_DPS &&
      a2 > 0.64f && a2 < 1.44f)
  {
    float norm = sqrtf(a2);
    float weight = (0.2f - fabsf(norm - 1.0f)) * 10.0f;
    if (weight > 1.0f)
    {
      weight = 1.0f;
    }
    if (weight > 0.0f)
    {
      float k = (IMU_ATTITUDE_KP * weight) / norm;
      wx += k * (a[1]*g_v[2] - a[2]*g_v[1]);
      wy += k * (a[2]*g_v[0] - a[0]*g_v[2]);
      wz += k * (a[0]*g_v[1] - a[1]*g_v[0]);
    }
  }

  /* 二阶中点法（RK2）更新铅垂向量，降低快转截断误差且不引入三角函数。 */
  float half_dt = 0.5f * dt;
  float mx = g_v[0] + (g_v[1]*wz - g_v[2]*wy) * half_dt;
  float my = g_v[1] + (g_v[2]*wx - g_v[0]*wz) * half_dt;
  float mz = g_v[2] + (g_v[0]*wy - g_v[1]*wx) * half_dt;
  float next[3] = {
    g_v[0] + (my*wz - mz*wy) * dt,
    g_v[1] + (mz*wx - mx*wz) * dt,
    g_v[2] + (mx*wy - my*wx) * dt
  };
  set_unit_vec(g_v, next);
  g_angles_dirty = true;
}

static void process_sample(const Icm45686_Sample *sample)
{
  if (g_have_sample && sample->sequence == g_sequence)
  {
    return;
  }
  uint32_t dt_ms = sample->timestamp_ms - g_time;
  uint32_t sequence_delta = sample->sequence - g_sequence;
  if (g_have_sample && sequence_delta > UINT32_MAX / 2U)
  {
    /* 驱动重初始化导致序号回退，重新校准；正常无符号回绕不受影响。 */
    ImuAttitude_Init();
  }
  bool contiguous = g_have_sample && sequence_delta == 1U &&
      dt_ms > 0U && dt_ms <= IMU_ATTITUDE_MAX_GAP_MS;
  if (g_have_sample && sequence_delta > 1U)
  {
    g_output.missed_samples += sequence_delta - 1U;
  }
  g_have_sample = true;
  g_sequence = sample->sequence;
  g_time = sample->timestamp_ms;
  g_output.timestamp_ms = g_time;
  if (!contiguous)
  {
    /* 不用最新一帧补积分未知历史；若已校准，记录当前角速度作为下一连续区间梯形左端点。 */
    bool stopped = wheels_stopped();
    if (g_output.calibrated)
    {
      float gyro_gap[3];
      map_gyro(sample, gyro_gap);
      for (unsigned i = 0U; i < 3U; ++i)
      {
        gyro_gap[i] -= g_bias[i];
      }
      g_prev_yaw_rate = project_yaw_rate(gyro_gap, stopped);
      g_have_prev_rate = true;
    }
    else
    {
      g_have_prev_rate = false;
    }
    g_output.valid = false;
    g_output.heading_continuous = false;
    reset_window();
    return;
  }

  float a[3], gyro[3];
  bool stationary = wheels_stopped();
  map_gyro(sample, gyro);
  for (unsigned i = 0U; i < 3U; ++i)
  {
    /* 直接转换原始数，避免驱动整数物理量的小数截断。 */
    a[i] = (float)sample->accel_raw[g_axis[i]] * g_sign[i] * ACCEL_INV_LSB;
    if (fabsf(gyro[i]) > IMU_ATTITUDE_STATIC_GYRO_DPS)
    {
      stationary = false;
    }
  }
  float a2 = a[0]*a[0] + a[1]*a[1] + a[2]*a[2];
  stationary = stationary && a2 >= 0.9025f && a2 <= 1.1025f;
  if (!stationary)
  {
    reset_window();
  }
  else if (static_window(gyro, a, dt_ms))
  {
    float win_s = (float)g_window_ms * 0.001f;
    float alpha = win_s / (IMU_ATTITUDE_BIAS_TAU_S + win_s);
    for (unsigned i = 0U; i < 3U; ++i)
    {
      g_bias[i] = g_output.calibrated ?
          g_bias[i] + alpha * (g_mean[i] - g_bias[i]) : g_mean[i];
    }
    if (!g_output.calibrated)
    {
      set_unit_vec(g_grav, g_accel_mean);
      memcpy(g_v, g_grav, sizeof(g_v));
      g_angles_dirty = true;
      g_yaw_deg = 0.0f;
      g_prev_yaw_rate = 0.0f;
      g_have_prev_rate = false;
      g_output.calibrated = true;
      g_output.heading_continuous = true;
    }
    else
    {
      /* 仅在停车静置满 2 s 后缓慢跟踪重力安装轴微变，运动/转圈期间永不更新。 */
      float unit_a[3] = {g_grav[0], g_grav[1], g_grav[2]};
      set_unit_vec(unit_a, g_accel_mean);
      for (unsigned i = 0U; i < 3U; ++i)
      {
        g_grav[i] += alpha * (unit_a[i] - g_grav[i]);
      }
      set_unit_vec(g_grav, g_grav);
    }
    reset_window();
  }
  if (!g_output.calibrated)
  {
    return;
  }
  for (unsigned i = 0U; i < 3U; ++i)
  {
    gyro[i] -= g_bias[i];
    g_output.gyro_dps[i] = gyro[i];
  }
  /* 优先使用 DWT 72 MHz 微秒步长，主机测试或首帧自动回退到毫秒步长。 */
  float dt = (sample->dt_us > 0U && sample->dt_us <= IMU_ATTITUDE_MAX_GAP_MS * 1000U) ?
      (float)sample->dt_us * 1e-6f : (float)dt_ms * 0.001f;
  float yaw_rate = project_yaw_rate(gyro, stationary);
  float avg_rate = g_have_prev_rate ? 0.5f * (g_prev_yaw_rate + yaw_rate) : yaw_rate;
  g_prev_yaw_rate = yaw_rate;
  g_have_prev_rate = true;
  g_yaw_deg = wrap_deg(g_yaw_deg + avg_rate * dt);

  update_up_vector(a, a2, gyro, dt);
  g_output.yaw_deg = g_yaw_deg;
  if (g_v[1]*g_v[1] + g_v[2]*g_v[2] > 0.01f)
  {
    g_output.yaw_rate_dps = yaw_rate;
    g_output.yaw_rate_valid = true;
  }
  else
  {
    g_output.yaw_rate_dps = 0.0f;
    g_output.yaw_rate_valid = false;
  }
  g_output.valid = true;
}

void ImuAttitude_Task(void)
{
  Icm45686_Sample sample;
  for (uint8_t i = 0U; i < ICM45686_FIFO_CAPACITY; ++i)
  {
    Icm45686_Result rc = Icm45686_PopSample(&sample);
    if (rc == ICM45686_OK)
    {
      process_sample(&sample);
      continue;
    }
    if (rc != ICM45686_NO_DATA)
    {
      g_output.valid = false;
      g_output.heading_continuous = false;
      g_have_prev_rate = false;
      reset_window();
    }
    return;
  }
}

bool ImuAttitude_IsCalibrated(void)
{
  return g_output.calibrated;
}

bool ImuAttitude_GetLatest(ImuAttitude_Sample *out)
{
  if (out == NULL)
  {
    return false;
  }
  bool valid = g_output.valid &&
      (uint32_t)(HAL_GetTick() - g_output.timestamp_ms) <= ICM45686_SAMPLE_MAX_AGE_MS;
  if (valid && g_angles_dirty)
  {
    /* 按需惰性求欧拉倾角，空闲或纯灰度循迹时不消耗 atan2f 软浮点时间。 */
    float cp = sqrtf(g_v[1]*g_v[1] + g_v[2]*g_v[2]);
    g_output.roll_deg = atan2f(g_v[1], g_v[2]) * DEG_PER_RAD;
    g_output.pitch_deg = atan2f(-g_v[0], cp) * DEG_PER_RAD;
    g_angles_dirty = false;
  }
  *out = g_output;
  out->valid = valid;
  if (!valid)
  {
    out->heading_continuous = false;
    out->yaw_rate_valid = false;
    out->yaw_rate_dps = 0.0f;
    return false;
  }
  return true;
}
