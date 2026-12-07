#include "motor.h"
#include "motor_config.h"
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

typedef struct
{
  int16_t applied;
  int16_t pending;
  uint8_t forward;
  uint8_t settle_ms;
  bool reversing;
} Motor_DriveState;

typedef struct
{
  uint16_t prev_cnt;
  uint8_t win_idx;
  int16_t window[MOTOR_SPEED_WINDOW_TICKS];
  int16_t tick_delta;
  int32_t win_sum;
  int32_t lpf_milli;
  int32_t total_count;
} Motor_EncoderState;

static Motor_DriveState g_motor[MOTOR_COUNT];
static Motor_EncoderState g_enc[MOTOR_COUNT];
static volatile uint8_t g_ready;

static inline bool valid(Motor_Id id)
{
  return (unsigned)id < MOTOR_COUNT;
}

static void apply(uint8_t id, int16_t value)
{
  Motor_DriveState *m = &g_motor[id];
  if (value != 0)
  {
    m->forward = (uint8_t)(value > 0);
    MotorPort_SetDirection(id, m->forward);
  }
  MotorPort_SetDuty(id, (uint16_t)(value < 0 ? -value : value));
  m->applied = value;
}

Motor_Result Motor_Init(void)
{
  if (g_ready)
  {
    return MOTOR_OK;
  }
  if (MotorPort_Init() != 0)
  {
    return MOTOR_ERR_HARDWARE;
  }

  memset(g_motor, 0, sizeof(g_motor));
  memset(g_enc, 0, sizeof(g_enc));
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
  {
    g_motor[i].forward = 1U;
    g_enc[i].prev_cnt = MotorPort_EncoderCount(i);
  }

  __DMB();
  g_ready = 1U;
  if (MotorPort_StartSampleTimer() != 0)
  {
    g_ready = 0U;
    return MOTOR_ERR_HARDWARE;
  }
  return MOTOR_OK;
}

void Motor_Tick1ms(void)
{
  if (!g_ready)
  {
    return;
  }

  for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
  {
    Motor_EncoderState *e = &g_enc[i];
    Motor_DriveState *m = &g_motor[i];
    uint16_t now = MotorPort_EncoderCount(i);
    uint16_t diff = (uint16_t)(now - e->prev_cnt);
    int32_t signed_diff = (diff < 32768U) ? (int32_t)diff : ((int32_t)diff - 65536);
    int16_t delta = (int16_t)(signed_diff * MotorPort_Binding(i)->encoder_sign);
    int32_t raw_milli;

    e->prev_cnt = now;
    e->tick_delta = delta;
    e->total_count += delta;

    /* 5 拍 O(1) 滑动窗口求和（等效最近 5 ms 总脉冲数） */
    e->win_sum += (int32_t)delta - (int32_t)e->window[e->win_idx];
    e->window[e->win_idx] = delta;
    if (++e->win_idx >= MOTOR_SPEED_WINDOW_TICKS)
    {
      e->win_idx = 0U;
    }

    /* 定点一阶低通滤波（内部放大 1000 倍保留小数精度，避免整数截断死区） */
    raw_milli = e->win_sum * 1000;
    e->lpf_milli += ((raw_milli - e->lpf_milli) * MOTOR_SPEED_LPF_ALPHA_PERMILLE) / 1000;

    /* 准时推进电机换向死区毫秒倒计时 */
    if (m->settle_ms > 0U)
    {
      if (--m->settle_ms == 0U && m->reversing)
      {
        m->reversing = false;
        apply(i, m->pending);
      }
    }
  }
}

void Motor_Task(void)
{
  /* 换向死区与编码器采样均已由 TIM1 1ms 硬件中断准时推进，避免主循环高频开关中断 */
}

Motor_Result Motor_SetOutput(Motor_Id id, int16_t value)
{
  uint32_t saved;
  Motor_DriveState *m;

  if (!valid(id) || value < -1000 || value > 1000)
  {
    return MOTOR_ERR_PARAM;
  }
  if (!g_ready)
  {
    return MOTOR_ERR_NOT_READY;
  }

  saved = __get_PRIMASK();
  __disable_irq();
  m = &g_motor[id];

  if (value == 0)
  {
    if (m->applied != 0 && !m->reversing)
    {
      m->settle_ms = MOTOR_REVERSE_WAIT_MS;
    }
    m->pending = 0;
    m->reversing = false;
    apply((uint8_t)id, 0);
  }
  else if (m->reversing)
  {
    /* 换向等待期间若目标切回原运动方向，无需继续锁死，立即恢复同向输出 */
    if ((value > 0) == (m->forward != 0U))
    {
      m->reversing = false;
      m->settle_ms = 0U;
      m->pending = 0;
      apply((uint8_t)id, value);
    }
    else
    {
      m->pending = value;
    }
  }
  else if (((value > 0) != (m->forward != 0U)) &&
           (m->applied != 0 || m->settle_ms != 0U))
  {
    if (m->applied != 0)
    {
      m->settle_ms = MOTOR_REVERSE_WAIT_MS;
    }
    apply((uint8_t)id, 0);
    m->pending = value;
    m->reversing = true;
  }
  else
  {
    apply((uint8_t)id, value);
  }

  __set_PRIMASK(saved);
  return MOTOR_OK;
}

Motor_Result Motor_Stop(Motor_Id id)
{
  return Motor_SetOutput(id, 0);
}

void Motor_StopAll(void)
{
  (void)Motor_Stop(MOTOR_1);
  (void)Motor_Stop(MOTOR_2);
}

int16_t Motor_GetOutput(Motor_Id id)
{
  return valid(id) ? g_motor[id].applied : 0;
}

int8_t Motor_GetDirection(Motor_Id id)
{
  return valid(id) ? (g_motor[id].forward ? 1 : -1) : 0;
}

const Motor_Binding *Motor_GetBinding(Motor_Id id)
{
  return valid(id) ? MotorPort_Binding((uint8_t)id) : NULL;
}

Motor_Result Motor_ReadEncoderCount(Motor_Id id, uint16_t *count)
{
  if (!valid(id) || count == NULL)
  {
    return MOTOR_ERR_PARAM;
  }
  if (!g_ready)
  {
    return MOTOR_ERR_NOT_READY;
  }
  *count = MotorPort_EncoderCount((uint8_t)id);
  return MOTOR_OK;
}

Motor_Result Motor_GetEncoderSample(Motor_Id id, Motor_EncoderSample *out)
{
  uint32_t saved;
  const Motor_EncoderState *e;
  int32_t lpf;

  if (!valid(id) || out == NULL)
  {
    return MOTOR_ERR_PARAM;
  }
  if (!g_ready)
  {
    return MOTOR_ERR_NOT_READY;
  }

  e = &g_enc[id];
  saved = __get_PRIMASK();
  __disable_irq();
  out->total_count = e->total_count;
  out->tick_delta = e->tick_delta;
  out->speed_raw = (int16_t)e->win_sum;
  lpf = e->lpf_milli;
  __set_PRIMASK(saved);

  out->speed_filt_milli = lpf;
  out->speed_filt = (int16_t)((lpf >= 0) ? ((lpf + 500) / 1000) : ((lpf - 500) / 1000));
  return MOTOR_OK;
}

Motor_Result Motor_ResetEncoderTotal(Motor_Id id)
{
  uint32_t saved;
  if (!valid(id))
  {
    return MOTOR_ERR_PARAM;
  }
  if (!g_ready)
  {
    return MOTOR_ERR_NOT_READY;
  }
  saved = __get_PRIMASK();
  __disable_irq();
  g_enc[id].total_count = 0;
  __set_PRIMASK(saved);
  return MOTOR_OK;
}

Motor_Result Motor_ReadEncoderDelta(Motor_Id id, int32_t *delta)
{
  Motor_EncoderSample sample;
  Motor_Result rc;
  if (delta == NULL)
  {
    return MOTOR_ERR_PARAM;
  }
  rc = Motor_GetEncoderSample(id, &sample);
  if (rc == MOTOR_OK)
  {
    *delta = sample.tick_delta;
  }
  return rc;
}

Motor_Result Motor_ResetEncoderDelta(Motor_Id id)
{
  return Motor_ResetEncoderTotal(id);
}
