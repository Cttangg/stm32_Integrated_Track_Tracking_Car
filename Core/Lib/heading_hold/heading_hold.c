#include "heading_hold.h"
#include "heading_hold_config.h"
#include "chassis.h"
#include "chassis_config.h"
#include "imu_attitude.h"
#include "main.h"
#include <stddef.h>

#define HEADING_KP_MAX_MILLI 20000
#define HEADING_KD_MAX_MILLI 2000

static uint8_t g_state = HEADING_HOLD_IDLE;
static int32_t g_kp = HEADING_KP_MILLI;
static int32_t g_kd = HEADING_KD_MILLI;
static int32_t g_cruise;
static int32_t g_target_mdeg;
static int32_t g_err_mdeg;
static int32_t g_rate_mdps;
static int32_t g_base;
static uint32_t g_sample_ts;
static uint32_t g_last_ms;

static int32_t wrap_mdeg(int32_t angle_mdeg)
{
  while (angle_mdeg >= 180000)
  {
    angle_mdeg -= 360000;
  }
  while (angle_mdeg < -180000)
  {
    angle_mdeg += 360000;
  }
  return angle_mdeg;
}

static bool read_attitude(int32_t *yaw_mdeg, int32_t *rate_mdps, uint32_t *ts_ms)
{
  ImuAttitude_Sample s;
  if (!ImuAttitude_GetLatest(&s) || !s.calibrated || !s.heading_continuous)
  {
    return false;
  }
  float rate = s.yaw_rate_valid ? s.yaw_rate_dps : s.gyro_dps[2];
  *yaw_mdeg = (int32_t)(s.yaw_deg * 1000.0f) * HEADING_YAW_SIGN;
  *rate_mdps = (int32_t)(rate * 1000.0f) * HEADING_YAW_SIGN;
  *ts_ms = s.timestamp_ms;
  return true;
}

bool HeadingHold_Start(int32_t cruise_mmps, int32_t rel_deg)
{
  int32_t yaw;
  int32_t rate;
  uint32_t ts;

  if (cruise_mmps < CHASSIS_CRUISE_MIN_MMPS || cruise_mmps > CHASSIS_CRUISE_MAX_MMPS ||
      rel_deg < -180 || rel_deg > 180)
  {
    return false;
  }
  if (!read_attitude(&yaw, &rate, &ts))
  {
    return false;
  }

  g_cruise = cruise_mmps;
  g_target_mdeg = wrap_mdeg(yaw + rel_deg * 1000);
  g_err_mdeg = wrap_mdeg(g_target_mdeg - yaw);
  g_rate_mdps = rate;
  g_base = cruise_mmps;
  g_sample_ts = ts;
  g_last_ms = HAL_GetTick();

  Chassis_Reset();
  if (!Chassis_Drive(cruise_mmps, 0))
  {
    g_state = HEADING_HOLD_FAULT;
    return false;
  }
  g_state = HEADING_HOLD_RUNNING;
  return true;
}

void HeadingHold_Stop(void)
{
  if (g_state == HEADING_HOLD_RUNNING)
  {
    g_state = HEADING_HOLD_IDLE;
  }
}

bool HeadingHold_SetGains(int32_t kp_milli, int32_t kd_milli)
{
  if (kp_milli < 0 || kp_milli > HEADING_KP_MAX_MILLI ||
      kd_milli < 0 || kd_milli > HEADING_KD_MAX_MILLI)
  {
    return false;
  }
  g_kp = kp_milli;
  g_kd = kd_milli;
  return true;
}

void HeadingHold_Task(void)
{
  int32_t yaw;
  int32_t rate;
  uint32_t ts;

  if (g_state != HEADING_HOLD_RUNNING)
  {
    return;
  }

  uint32_t now = HAL_GetTick();
  if ((uint32_t)(now - g_last_ms) < HEADING_PERIOD_MS)
  {
    return;
  }
  g_last_ms += HEADING_PERIOD_MS;
  if ((uint32_t)(now - g_last_ms) >= HEADING_PERIOD_MS)
  {
    g_last_ms = now;
  }

  if (!read_attitude(&yaw, &rate, &ts))
  {
    g_state = HEADING_HOLD_FAULT;
    Chassis_Stop();
    return;
  }
  if (ts == g_sample_ts)
  {
    return;
  }
  g_sample_ts = ts;

  int32_t e = wrap_mdeg(g_target_mdeg - yaw);
  g_err_mdeg = e;
  g_rate_mdps = rate;

  /* kp <= 20000, |e| <= 180000 -> kp * (e / 10) <= 3.6e8；kd <= 2000, rate_c 限幅防溢出。 */
  int32_t rate_c = rate / 10;
  if (rate_c > 100000)
  {
    rate_c = 100000;
  }
  else if (rate_c < -100000)
  {
    rate_c = -100000;
  }
  int32_t omega = (g_kp * (e / 10)) / 100 - (g_kd * rate_c) / 100;
  if (omega > 400000)
  {
    omega = 400000;
  }
  else if (omega < -400000)
  {
    omega = -400000;
  }
  /* dv = ω[mdps] × 40 mm × π / 180000 ≈ (ω / 10) × 6981 / 1000000；取负：e > 0 需左转 = 右轮快。 */
  int32_t dv = -((omega / 10) * 6981) / 1000000;

  int32_t abs_e = e < 0 ? -e : e;
  g_base = Chassis_Base(g_cruise, (HEADING_SLOW_PER_DEG * abs_e) / 1000);
  if (!Chassis_Drive(g_base, dv))
  {
    g_state = HEADING_HOLD_FAULT;
  }
}

void HeadingHold_GetStatus(HeadingHold_Status *out)
{
  if (out == NULL)
  {
    return;
  }
  if (g_state == HEADING_HOLD_RUNNING)
  {
    out->error_01deg = (int16_t)(g_err_mdeg / 100);
    out->rate_01dps = (int16_t)(g_rate_mdps / 100);
    out->dv_mmps = (int16_t)Chassis_Dv();
    out->base_mmps = (int16_t)g_base;
    out->state = g_state;
    return;
  }

  int32_t yaw = 0;
  int32_t rate = 0;
  uint32_t ts = 0U;
  (void)read_attitude(&yaw, &rate, &ts);
  out->error_01deg = (int16_t)(yaw / 100);
  out->rate_01dps = (int16_t)(rate / 100);
  out->dv_mmps = 0;
  out->base_mmps = 0;
  out->state = g_state;
}
