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

static const uint8_t g_axis[3] = IMU_ATTITUDE_AXIS_INDEX;
static const float g_sign[3] = IMU_ATTITUDE_AXIS_SIGN;
static float g_q[4];
static float g_bias[3], g_mean[3], g_m2[3];
static float g_accel_mean[3], g_accel_m2[3];
static int64_t g_counts[2];
static uint32_t g_sequence, g_time, g_window_ms;
static uint16_t g_window_count;
static bool g_have_sample, g_have_counts;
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
  memset(g_q, 0, sizeof(g_q));
  g_q[0] = 1.0f;
  g_have_sample = false;
  g_have_counts = false;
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
    if (wheel.total_counts != g_counts[i] || wheel.enabled ||
        wheel.target_milli != 0 || Motor_GetOutput((Motor_Id)i) != 0)
    {
      stopped = false;
    }
    g_counts[i] = wheel.total_counts;
  }
  g_have_counts = true;
  return stopped;
}

static bool static_window(const float gyro[3], const float accel[3], uint32_t elapsed_ms)
{
  ++g_window_count;
  g_window_ms += elapsed_ms;
  for (unsigned i = 0U; i < 3U; ++i)
  {
    float delta = gyro[i] - g_mean[i];
    g_mean[i] += delta / (float)g_window_count;
    g_m2[i] += delta * (gyro[i] - g_mean[i]);
    delta = accel[i] - g_accel_mean[i];
    g_accel_mean[i] += delta / (float)g_window_count;
    g_accel_m2[i] += delta * (accel[i] - g_accel_mean[i]);
  }
  if (g_window_count < IMU_ATTITUDE_CALIBRATION_SAMPLES)
  {
    return false;
  }
  for (unsigned i = 0U; i < 3U; ++i)
  {
    if (g_m2[i] / (float)(g_window_count - 1U) > IMU_ATTITUDE_STATIC_VARIANCE ||
        g_accel_m2[i] / (float)(g_window_count - 1U) > IMU_ATTITUDE_STATIC_ACCEL_VARIANCE)
    {
      reset_window();
      return false;
    }
  }
  return true;
}

/* 静止时利用重力初始化倾角，初始航向设零。 */
static void initialize_tilt(const float a[3])
{
  float roll = atan2f(a[1], a[2]);
  float pitch = atan2f(-a[0], sqrtf(a[1]*a[1] + a[2]*a[2]));
  float cr = cosf(roll * 0.5f), sr = sinf(roll * 0.5f);
  float cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);
  g_q[0] = cr * cp;
  g_q[1] = sr * cp;
  g_q[2] = cr * sp;
  g_q[3] = -sr * sp;
}

static void update_quaternion(const float a[3], const float gyro[3], float dt)
{
  float w = g_q[0], x = g_q[1], y = g_q[2], z = g_q[3];
  float norm = sqrtf(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]);
  float omega[3];
  for (unsigned i = 0U; i < 3U; ++i)
  {
    omega[i] = gyro[i] * RAD_PER_DEG;
  }
  /* 0.9..1.1g全权重，至0.8/1.2g线性降为零；运动加速度仍可能混入。 */
  float weight = (0.2f - fabsf(norm - 1.0f)) * 10.0f;
  if (weight > 1.0f) weight = 1.0f;
  if (weight > 0.0f && norm > 0.0f)
  {
    float ax = a[0]/norm, ay = a[1]/norm, az = a[2]/norm;
    float vx = 2.0f*(x*z - w*y);
    float vy = 2.0f*(w*x + y*z);
    float vz = 1.0f - 2.0f*(x*x + y*y);
    omega[0] += IMU_ATTITUDE_KP * weight * (ay*vz - az*vy);
    omega[1] += IMU_ATTITUDE_KP * weight * (az*vx - ax*vz);
    omega[2] += IMU_ATTITUDE_KP * weight * (ax*vy - ay*vx);
  }
  float half_dt = 0.5f * dt;
  g_q[0] = w + (-x*omega[0] - y*omega[1] - z*omega[2])*half_dt;
  g_q[1] = x + ( w*omega[0] + y*omega[2] - z*omega[1])*half_dt;
  g_q[2] = y + ( w*omega[1] - x*omega[2] + z*omega[0])*half_dt;
  g_q[3] = z + ( w*omega[2] + x*omega[1] - y*omega[0])*half_dt;
  norm = sqrtf(g_q[0]*g_q[0] + g_q[1]*g_q[1] +
               g_q[2]*g_q[2] + g_q[3]*g_q[3]);
  for (unsigned i = 0U; i < 4U; ++i)
  {
    g_q[i] /= norm;
  }
}

void ImuAttitude_Task(void)
{
  Icm45686_Sample sample;
  if (Icm45686_GetLatest(&sample) != ICM45686_OK)
  {
    g_output.valid = false;
    g_output.heading_continuous = false;
    reset_window();
    return;
  }
  if (g_have_sample && sample.sequence == g_sequence)
  {
    return;
  }
  uint32_t dt_ms = sample.timestamp_ms - g_time;
  uint32_t sequence_delta = sample.sequence - g_sequence;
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
  g_sequence = sample.sequence;
  g_time = sample.timestamp_ms;
  g_output.timestamp_ms = g_time;
  if (!contiguous)
  {
    /* 不用最新一帧补积分未知历史；姿态保留，漏帧计数向上层暴露。 */
    g_output.valid = false;
    g_output.heading_continuous = false;
    reset_window();
    (void)wheels_stopped();
    return;
  }

  float a[3], gyro[3];
  bool stationary = wheels_stopped();
  for (unsigned i = 0U; i < 3U; ++i)
  {
    /* 直接转换原始数，避免驱动整数物理量的小数截断。 */
    a[i] = (float)sample.accel_raw[g_axis[i]] * g_sign[i] / 8192.0f;
    gyro[i] = (float)sample.gyro_raw[g_axis[i]] * g_sign[i] / 32.768f;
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
    float alpha = (float)g_window_ms * 0.001f /
        (IMU_ATTITUDE_BIAS_TAU_S + (float)g_window_ms * 0.001f);
    for (unsigned i = 0U; i < 3U; ++i)
    {
      g_bias[i] = g_output.calibrated ?
          g_bias[i] + alpha * (g_mean[i] - g_bias[i]) : g_mean[i];
    }
    if (!g_output.calibrated)
    {
      initialize_tilt(g_accel_mean);
      g_output.calibrated = true;
      g_output.heading_continuous = true;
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
  update_quaternion(a, gyro, (float)dt_ms * 0.001f);
  g_output.valid = true;
}

bool ImuAttitude_GetLatest(ImuAttitude_Sample *out)
{
  if (out == NULL)
  {
    return false;
  }
  *out = g_output;
  out->valid = out->valid &&
      (uint32_t)(HAL_GetTick() - out->timestamp_ms) <= ICM45686_SAMPLE_MAX_AGE_MS;
  if (!out->valid) out->heading_continuous = false;
  out->yaw_rate_valid = false;
  if (!out->valid)
  {
    return false;
  }
  float w = g_q[0], x = g_q[1], y = g_q[2], z = g_q[3];
  float sin_pitch = 2.0f * (w*y - z*x);
  if (sin_pitch > 1.0f) sin_pitch = 1.0f;
  if (sin_pitch < -1.0f) sin_pitch = -1.0f;
  float roll = atan2f(2.0f*(w*x + y*z), 1.0f - 2.0f*(x*x + y*y));
  float pitch = asinf(sin_pitch);
  out->roll_deg = roll * DEG_PER_RAD;
  out->pitch_deg = pitch * DEG_PER_RAD;
  out->yaw_deg = atan2f(2.0f*(w*z + x*y),
      1.0f - 2.0f*(y*y + z*z)) * DEG_PER_RAD;
  if (out->yaw_deg >= 180.0f) out->yaw_deg -= 360.0f;
  float cp = cosf(pitch);
  if (fabsf(cp) > 0.1f)
  {
    out->yaw_rate_dps = (sinf(roll)*out->gyro_dps[1] +
        cosf(roll)*out->gyro_dps[2]) / cp;
    out->yaw_rate_valid = true;
  }
  return true;
}
