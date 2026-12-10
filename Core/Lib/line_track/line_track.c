#include "line_track.h"
#include "line_track_config.h"
#include "grayscale.h"
#include "motor.h"
#include "main.h"
#include <stddef.h>

#define LINE_TRACK_KP_MAX_MILLI 50000
#define LINE_TRACK_KD_MAX_MS 2000

static volatile uint8_t g_state = LINE_TRACK_IDLE;

/* 1 ms 采样中断侧状态，与前台交互时通过 PRIMASK 临界区保护。 */
static uint8_t g_h1;
static uint8_t g_h2;
static uint8_t g_bitmap;
static int32_t g_last_pos;
static int32_t g_sum;
static uint16_t g_valid;
static uint16_t g_wide;
static uint16_t g_ticks;

/* 5 ms 前台控制侧状态。 */
static int32_t g_kp = LINE_TRACK_KP_MILLI;
static int32_t g_kd = LINE_TRACK_KD_MS;
static int32_t g_cruise;
static uint32_t g_run_ms;
static uint32_t g_start_ms;
static uint32_t g_last_ms;
static int32_t g_err;
static int32_t g_d_q4;
static int32_t g_dv;
static int32_t g_base;
static uint16_t g_lost_ms;
static uint16_t g_wide_ms;
static int32_t g_cmd[MOTOR_COUNT];

static int32_t clamp_i32(int32_t value, int32_t lo, int32_t hi)
{
  if (value < lo)
  {
    return lo;
  }
  if (value > hi)
  {
    return hi;
  }
  return value;
}

static void finish(LineTrack_State reason)
{
  g_state = (uint8_t)reason;
  g_dv = 0;
  Motor_StopAll();
}

static void set_wheels(int32_t left_mmps, int32_t right_mmps)
{
  int32_t targets[MOTOR_COUNT];
  targets[MOTOR_1] = (left_mmps * LINE_TRACK_MILLI_PER_MMPS_X100) / 100;
  targets[MOTOR_2] = (right_mmps * LINE_TRACK_MILLI_PER_MMPS_X100) / 100;

  for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
  {
    if (targets[i] != g_cmd[i])
    {
      if (Motor_SetSpeed((Motor_Id)i, targets[i]) != MOTOR_OK)
      {
        finish(LINE_TRACK_FAULT);
        return;
      }
      g_cmd[i] = targets[i];
    }
  }
}

bool LineTrack_Start(int32_t cruise_mmps, uint32_t run_ms)
{
  uint32_t saved;

  if (cruise_mmps < LINE_TRACK_CRUISE_MIN_MMPS ||
      cruise_mmps > LINE_TRACK_CRUISE_MAX_MMPS ||
      run_ms < 1U || run_ms > LINE_TRACK_RUN_MAX_MS)
  {
    return false;
  }

  saved = __get_PRIMASK();
  __disable_irq();
  g_state = LINE_TRACK_IDLE;
  g_h1 = 0U;
  g_h2 = 0U;
  g_bitmap = 0U;
  g_last_pos = 0;
  g_sum = 0;
  g_valid = 0U;
  g_wide = 0U;
  g_ticks = 0U;
  __set_PRIMASK(saved);

  g_cruise = cruise_mmps;
  g_run_ms = run_ms;
  g_err = 0;
  g_d_q4 = 0;
  g_dv = 0;
  g_base = cruise_mmps;
  g_lost_ms = 0U;
  g_wide_ms = 0U;
  g_cmd[MOTOR_1] = 0;
  g_cmd[MOTOR_2] = 0;
  g_start_ms = HAL_GetTick();
  g_last_ms = g_start_ms;
  g_state = LINE_TRACK_RUNNING;

  set_wheels(cruise_mmps, cruise_mmps);
  return g_state == LINE_TRACK_RUNNING;
}

void LineTrack_Stop(void)
{
  if (g_state == LINE_TRACK_RUNNING)
  {
    g_state = LINE_TRACK_IDLE;
  }
}

bool LineTrack_SetGains(int32_t kp_milli, int32_t kd_ms)
{
  if (kp_milli < 0 || kp_milli > LINE_TRACK_KP_MAX_MILLI ||
      kd_ms < 0 || kd_ms > LINE_TRACK_KD_MAX_MS)
  {
    return false;
  }
  g_kp = kp_milli;
  g_kd = kd_ms;
  return true;
}

void LineTrack_Tick1ms(void)
{
  if (g_state != LINE_TRACK_RUNNING)
  {
    return;
  }

  uint8_t raw = Grayscale_Read();
  /* 3 拍多数表决：任意两拍同为 1 才置位，滤除单拍反光毛刺。 */
  uint8_t bits = (uint8_t)((raw & g_h1) | (raw & g_h2) | (g_h1 & g_h2));
  g_h2 = g_h1;
  g_h1 = raw;
  g_bitmap = bits;
  g_ticks++;

  uint8_t wide = 0U;
  uint8_t found = 0U;
  int32_t best = 0;
  int32_t best_dist = 0;

  while (bits != 0U)
  {
    uint32_t a = (uint32_t)__builtin_ctz((unsigned int)bits);
    uint32_t run = (uint32_t)__builtin_ctz(~((unsigned int)bits >> a));
    bits &= (uint8_t)~(((1U << run) - 1U) << a);
    if (run >= LINE_TRACK_WIDE_COUNT)
    {
      wide = 1U;
      continue;
    }
    int32_t pos = (int32_t)(2U * a + run - 1U) * (LINE_TRACK_PITCH_01MM / 2) -
                  7 * (LINE_TRACK_PITCH_01MM / 2);
    int32_t dist = pos >= g_last_pos ? pos - g_last_pos : g_last_pos - pos;
    if (!found || dist < best_dist)
    {
      best = pos;
      best_dist = dist;
      found = 1U;
    }
  }

  if (wide != 0U)
  {
    g_wide++;
  }
  else if (found != 0U)
  {
    g_sum += best;
    g_valid++;
    g_last_pos = best;
  }
}

void LineTrack_Task(void)
{
  if (g_state != LINE_TRACK_RUNNING)
  {
    return;
  }

  uint32_t now = HAL_GetTick();
  if ((uint32_t)(now - g_last_ms) < LINE_TRACK_PERIOD_MS)
  {
    return;
  }
  g_last_ms += LINE_TRACK_PERIOD_MS;
  if ((uint32_t)(now - g_last_ms) >= LINE_TRACK_PERIOD_MS)
  {
    g_last_ms = now;
  }

  if ((uint32_t)(now - g_start_ms) >= g_run_ms)
  {
    finish(LINE_TRACK_DONE);
    return;
  }

  uint32_t saved = __get_PRIMASK();
  __disable_irq();
  int32_t sum = g_sum;
  uint16_t valid = g_valid;
  uint16_t wide = g_wide;
  g_sum = 0;
  g_valid = 0U;
  g_wide = 0U;
  g_ticks = 0U;
  __set_PRIMASK(saved);

  if (valid == 0U && wide > 0U)
  {
    g_wide_ms += LINE_TRACK_PERIOD_MS;
    if (g_wide_ms >= LINE_TRACK_WIDE_TIMEOUT_MS)
    {
      finish(LINE_TRACK_WIDE);
    }
    return;
  }
  g_wide_ms = 0U;

  int32_t e;
  int32_t d;
  if (valid == 0U)
  {
    g_lost_ms += LINE_TRACK_PERIOD_MS;
    if (g_lost_ms >= LINE_TRACK_LOST_TIMEOUT_MS)
    {
      finish(LINE_TRACK_LOST);
      return;
    }
    int32_t abs_prev = g_err < 0 ? -g_err : g_err;
    if (abs_prev >= LINE_TRACK_EDGE_01MM)
    {
      e = g_err > 0 ? LINE_TRACK_LOST_HOLD_01MM : -LINE_TRACK_LOST_HOLD_01MM;
    }
    else
    {
      e = g_err;
    }
    d = 0;
  }
  else
  {
    g_lost_ms = 0U;
    e = sum / (int32_t)valid;
    d = e - g_err;
  }
  g_err = e;

  /* 一阶低通滤波微分项（Q4 定点，α = 5/8），避免 8 路阶梯跳变放大尖峰。 */
  g_d_q4 += ((d * 16) - g_d_q4) * 3 / 8;
  int32_t dv = (g_kp * e) / 10000 + (g_kd * g_d_q4) / 800;

  int32_t abs_e = e < 0 ? -e : e;
  int32_t base_min = g_cruise < LINE_TRACK_BASE_MIN_MMPS ? g_cruise : LINE_TRACK_BASE_MIN_MMPS;
  int32_t base = g_cruise - (LINE_TRACK_SLOW_PER_MM * abs_e) / 10;
  if (base < base_min)
  {
    base = base_min;
  }

  int32_t lim = base - LINE_TRACK_WHEEL_MIN_MMPS;
  if (lim < 0)
  {
    lim = 0;
  }
  if (lim > LINE_TRACK_DV_MAX_MMPS)
  {
    lim = LINE_TRACK_DV_MAX_MMPS;
  }

  dv = clamp_i32(dv, -lim, lim);
  dv = clamp_i32(dv, g_dv - LINE_TRACK_DV_STEP_MMPS, g_dv + LINE_TRACK_DV_STEP_MMPS);
  dv = clamp_i32(dv, -lim, lim);
  g_dv = dv;
  g_base = base;

  set_wheels(base + dv, base - dv);
}

void LineTrack_GetStatus(LineTrack_Status *out)
{
  if (out == NULL)
  {
    return;
  }
  out->error_01mm = (int16_t)g_err;
  out->dv_mmps = (int16_t)g_dv;
  out->base_mmps = (int16_t)g_base;
  out->bitmap = g_bitmap;
  out->state = g_state;
}
