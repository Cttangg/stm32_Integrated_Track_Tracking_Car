#include "line_track.h"
#include "line_track_config.h"
#include "grayscale.h"
#include "motor.h"
#include "main.h"

#include <assert.h>
#include <stdio.h>

static uint32_t g_tick;
static uint8_t g_gray;
static int32_t g_motor_target[MOTOR_COUNT];
static uint32_t g_set_speed_calls[MOTOR_COUNT];
static uint32_t g_stop_all_calls;

uint32_t HAL_GetTick(void)
{
  return g_tick;
}

uint8_t Grayscale_Read(void)
{
  return g_gray;
}

Motor_Result Motor_SetSpeed(Motor_Id id, int32_t target_milli)
{
  assert(id < MOTOR_COUNT);
  g_motor_target[id] = target_milli;
  g_set_speed_calls[id]++;
  return MOTOR_OK;
}

void Motor_StopAll(void)
{
  g_stop_all_calls++;
}

static void reset_env(void)
{
  LineTrack_Stop();
  assert(LineTrack_SetGains(LINE_TRACK_KP_MILLI, LINE_TRACK_KD_MS));
  g_tick = 100U;
  g_gray = 0x18U;
  g_motor_target[MOTOR_1] = 0;
  g_motor_target[MOTOR_2] = 0;
  g_set_speed_calls[MOTOR_1] = 0U;
  g_set_speed_calls[MOTOR_2] = 0U;
  g_stop_all_calls = 0U;
}

static void step_1ms(uint8_t gray)
{
  g_gray = gray;
  g_tick++;
  LineTrack_Tick1ms();
  LineTrack_Task();
}

static void run_ms(uint32_t ms, uint8_t gray)
{
  for (uint32_t i = 0U; i < ms; i++)
  {
    step_1ms(gray);
  }
}

static void test_start_and_bounds(void)
{
  reset_env();
  assert(!LineTrack_Start(199, 1000U));
  assert(!LineTrack_Start(801, 1000U));
  assert(!LineTrack_Start(600, 0U));
  assert(!LineTrack_Start(600, 5001U));

  assert(LineTrack_Start(600, 5000U));
  assert(g_motor_target[MOTOR_1] == 20568);
  assert(g_motor_target[MOTOR_2] == 20568);
  assert(g_set_speed_calls[MOTOR_1] == 1U);
  assert(g_set_speed_calls[MOTOR_2] == 1U);
}

static void test_glitch_filter_and_no_redundant_calls(void)
{
  LineTrack_Status st;
  reset_env();
  assert(LineTrack_Start(600, 5000U));
  run_ms(10U, 0x18U);
  LineTrack_GetStatus(&st);
  assert(st.error_01mm == 0);
  assert(st.dv_mmps == 0);
  uint32_t calls_l = g_set_speed_calls[MOTOR_1];
  uint32_t calls_r = g_set_speed_calls[MOTOR_2];

  /* 1 ms 单拍毛刺 0x80 应被 3 拍多数表决滤除，目标不变且不重复调用 Motor_SetSpeed。 */
  step_1ms(0x80U);
  run_ms(4U, 0x18U);
  LineTrack_GetStatus(&st);
  assert(st.error_01mm == 0);
  assert(st.dv_mmps == 0);
  assert(g_motor_target[MOTOR_1] == 20568);
  assert(g_motor_target[MOTOR_2] == 20568);
  assert(g_set_speed_calls[MOTOR_1] == calls_l);
  assert(g_set_speed_calls[MOTOR_2] == calls_r);
}

static void test_right_and_left_slew_limits(void)
{
  LineTrack_Status st;
  reset_env();
  assert(LineTrack_Start(600, 5000U));

  int16_t prev_dv = 0;
  for (uint32_t k = 0U; k < 20U; k++)
  {
    run_ms(5U, 0x80U);
    LineTrack_GetStatus(&st);
    assert(st.error_01mm == 350);
    assert(st.dv_mmps - prev_dv <= LINE_TRACK_DV_STEP_MMPS);
    assert(st.dv_mmps >= prev_dv);
    int32_t lim = st.base_mmps - LINE_TRACK_WHEEL_MIN_MMPS;
    if (lim > LINE_TRACK_DV_MAX_MMPS)
    {
      lim = LINE_TRACK_DV_MAX_MMPS;
    }
    assert(st.dv_mmps <= lim);
    prev_dv = st.dv_mmps;
  }
  assert(st.dv_mmps > 0);
  assert(g_motor_target[MOTOR_1] > g_motor_target[MOTOR_2]);

  /* 持续 bit0（0x01）：方向相反，右轮更快。 */
  reset_env();
  assert(LineTrack_Start(600, 5000U));
  run_ms(80U, 0x01U);
  LineTrack_GetStatus(&st);
  assert(st.error_01mm == -350);
  assert(st.dv_mmps < 0);
  assert(g_motor_target[MOTOR_2] > g_motor_target[MOTOR_1]);
}

static void test_center_and_split_cluster(void)
{
  LineTrack_Status st;
  reset_env();
  assert(LineTrack_Start(600, 5000U));
  run_ms(10U, 0x18U);
  LineTrack_GetStatus(&st);
  assert(st.error_01mm == 0);

  /* 同时出现中心 0x18 和边缘干扰 0x80，应选靠近上次位置 0 的 0x18 段。 */
  run_ms(10U, 0x18U | 0x80U);
  LineTrack_GetStatus(&st);
  assert(st.error_01mm == 0);
}

static void test_lost_hold_and_timeout(void)
{
  LineTrack_Status st;
  reset_env();
  assert(LineTrack_Start(600, 5000U));
  run_ms(15U, 0x80U);
  LineTrack_GetStatus(&st);
  assert(st.error_01mm == 350);

  /* 偏右后全白：先锁存 +450 继续纠偏。 */
  run_ms(50U, 0x00U);
  LineTrack_GetStatus(&st);
  assert(st.state == LINE_TRACK_RUNNING);
  assert(st.error_01mm == LINE_TRACK_LOST_HOLD_01MM);

  /* 累计丢线满 300 ms 应停机并置状态 LOST。 */
  run_ms(260U, 0x00U);
  LineTrack_GetStatus(&st);
  assert(st.state == LINE_TRACK_LOST);
  assert(g_stop_all_calls == 1U);
}

static void test_wide_timeout(void)
{
  LineTrack_Status st;
  reset_env();
  assert(LineTrack_Start(600, 5000U));
  run_ms(50U, 0xFFU);
  LineTrack_GetStatus(&st);
  assert(st.state == LINE_TRACK_RUNNING);

  run_ms(60U, 0xFFU);
  LineTrack_GetStatus(&st);
  assert(st.state == LINE_TRACK_WIDE);
  assert(g_stop_all_calls == 1U);
}

static void test_run_timeout_done(void)
{
  LineTrack_Status st;
  reset_env();
  assert(LineTrack_Start(600, 100U));
  run_ms(95U, 0x18U);
  LineTrack_GetStatus(&st);
  assert(st.state == LINE_TRACK_RUNNING);

  run_ms(5U, 0x18U);
  LineTrack_GetStatus(&st);
  assert(st.state == LINE_TRACK_DONE);
  assert(g_stop_all_calls == 1U);
}

int main(void)
{
  test_start_and_bounds();
  test_glitch_filter_and_no_redundant_calls();
  test_right_and_left_slew_limits();
  test_center_and_split_cluster();
  test_lost_hold_and_timeout();
  test_wide_timeout();
  test_run_timeout_done();
  printf("line_track host tests passed\n");
  return 0;
}
