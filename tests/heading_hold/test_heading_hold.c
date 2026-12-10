#include "heading_hold.h"
#include "heading_hold_config.h"
#include "chassis_config.h"
#include "imu_attitude.h"
#include "motor.h"
#include "main.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint32_t g_tick;
static ImuAttitude_Sample g_att;
static bool g_att_ok;
static int32_t g_motor_target[MOTOR_COUNT];
static uint32_t g_stop_all_calls;

uint32_t HAL_GetTick(void)
{
  return g_tick;
}

bool ImuAttitude_GetLatest(ImuAttitude_Sample *out)
{
  if (!g_att_ok)
  {
    return false;
  }
  *out = g_att;
  return true;
}

Motor_Result Motor_SetSpeed(Motor_Id id, int32_t target_milli)
{
  assert(id < MOTOR_COUNT);
  g_motor_target[id] = target_milli;
  return MOTOR_OK;
}

void Motor_StopAll(void)
{
  g_stop_all_calls++;
}

static void reset_env(void)
{
  HeadingHold_Stop();
  assert(HeadingHold_SetGains(HEADING_KP_MILLI, HEADING_KD_MILLI));
  g_tick = 100U;
  memset(&g_att, 0, sizeof(g_att));
  g_att.calibrated = true;
  g_att.valid = true;
  g_att.heading_continuous = true;
  g_att.yaw_rate_valid = true;
  g_att.timestamp_ms = g_tick;
  g_att_ok = true;
  g_motor_target[MOTOR_1] = 0;
  g_motor_target[MOTOR_2] = 0;
  g_stop_all_calls = 0U;
}

static void step_5ms(float yaw_deg, float rate_dps)
{
  g_tick += HEADING_PERIOD_MS;
  g_att.yaw_deg = yaw_deg;
  g_att.yaw_rate_dps = rate_dps;
  g_att.gyro_dps[2] = rate_dps;
  g_att.timestamp_ms = g_tick;
  HeadingHold_Task();
}

static void test_uncalibrated_and_bounds(void)
{
  reset_env();
  g_att.calibrated = false;
  assert(!HeadingHold_Start(600, 0));

  g_att.calibrated = true;
  assert(!HeadingHold_Start(199, 0));
  assert(!HeadingHold_Start(801, 0));
  assert(!HeadingHold_Start(600, 181));
  assert(!HeadingHold_Start(600, -181));

  assert(!HeadingHold_SetGains(-1, 0));
  assert(!HeadingHold_SetGains(20001, 0));
  assert(!HeadingHold_SetGains(8000, -1));
  assert(!HeadingHold_SetGains(8000, 2001));
}

static void test_left_turn_and_slew_limit(void)
{
  HeadingHold_Status st;
  reset_env();
  g_att.yaw_deg = 0.0f;
  assert(HeadingHold_Start(600, 30));

  int16_t prev_dv = 0;
  for (uint32_t k = 0U; k < 10U; k++)
  {
    step_5ms(0.0f, 0.0f);
    HeadingHold_GetStatus(&st);
    assert(st.error_01deg == 300);
    int32_t delta = st.dv_mmps - prev_dv;
    if (delta < 0)
    {
      delta = -delta;
    }
    assert(delta <= CHASSIS_DV_STEP_MMPS);
    prev_dv = st.dv_mmps;
  }
  assert(st.dv_mmps < 0);
  assert(g_motor_target[MOTOR_2] > g_motor_target[MOTOR_1]);
}

static void test_wrap_around_180(void)
{
  HeadingHold_Status st;
  reset_env();
  g_att.yaw_deg = 170.0f;
  /* 目标 = wrap(170 + 20) = -170°，误差应为 +20° 向左转。 */
  assert(HeadingHold_Start(600, 20));
  step_5ms(170.0f, 0.0f);
  HeadingHold_GetStatus(&st);
  assert(st.error_01deg == 200);
  assert(st.dv_mmps < 0);
  assert(g_motor_target[MOTOR_2] > g_motor_target[MOTOR_1]);
}

static void test_rate_damping(void)
{
  HeadingHold_Status st0;
  HeadingHold_Status st1;

  /* 无角速度时的稳态差速。 */
  reset_env();
  assert(HeadingHold_Start(600, 5));
  for (uint32_t k = 0U; k < 5U; k++)
  {
    step_5ms(0.0f, 0.0f);
  }
  HeadingHold_GetStatus(&st0);

  /* 同误差下叠加正向角速度（已向左转），|dv| 应减小。 */
  reset_env();
  assert(HeadingHold_Start(600, 5));
  for (uint32_t k = 0U; k < 5U; k++)
  {
    step_5ms(0.0f, 80.0f);
  }
  HeadingHold_GetStatus(&st1);
  assert(st0.dv_mmps < 0);
  assert(st1.dv_mmps > st0.dv_mmps);
}

static void test_attitude_fault(void)
{
  HeadingHold_Status st;
  reset_env();
  assert(HeadingHold_Start(600, 0));
  step_5ms(0.0f, 0.0f);

  g_att.heading_continuous = false;
  step_5ms(0.0f, 0.0f);
  HeadingHold_GetStatus(&st);
  assert(st.state == HEADING_HOLD_FAULT);
  assert(g_stop_all_calls == 1U);
}

static void test_phase_lock_retry(void)
{
  HeadingHold_Status st;
  reset_env();
  g_att.yaw_deg = 0.0f;
  assert(HeadingHold_Start(600, 10));

  /* 第 5 ms 时 IMU 尚未刷新（timestamp 未变），第 6 ms 才刷新，应立刻补检并更新差速。 */
  g_tick += HEADING_PERIOD_MS;
  HeadingHold_Task();
  HeadingHold_GetStatus(&st);
  assert(st.dv_mmps == 0);

  g_tick += 1U;
  g_att.timestamp_ms = g_tick;
  HeadingHold_Task();
  HeadingHold_GetStatus(&st);
  assert(st.dv_mmps < 0);
}

int main(void)
{
  test_uncalibrated_and_bounds();
  test_left_turn_and_slew_limit();
  test_wrap_around_180();
  test_rate_damping();
  test_attitude_fault();
  test_phase_lock_retry();
  printf("heading_hold host tests passed\n");
  return 0;
}
