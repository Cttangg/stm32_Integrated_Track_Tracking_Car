#include "motor.h"
#include "motor_port.h"
#include "motor_config.h"
#include <stdbool.h>
#include <stddef.h>
typedef struct
{
  int16_t applied, pending;
  uint32_t apply_at;
  uint8_t forward;
  bool reversing, settling;
} Motor_State;
static Motor_State g_motor[MOTOR_COUNT];
static volatile bool g_ready;
typedef struct
{
  int64_t total;
  int32_t window[MOTOR_SPEED_WINDOW_TICKS];
  int32_t sum, speed_milli, display_sum, display_counts;
  int32_t target, kp, ki, previous_error, output_milli;
  uint16_t previous_count;
  int16_t pwm_target;
  bool enabled;
} Motor_SpeedState;
static Motor_SpeedState g_speed[MOTOR_COUNT];
static uint8_t g_window_index, g_control_ticks, g_display_ticks;
extern TIM_HandleTypeDef htim1;
static void set_output(uint8_t id, int16_t value);
static bool valid(Motor_Id id) { return (unsigned)id < MOTOR_COUNT; }
static void apply(uint8_t id, int16_t value)
{
  Motor_State *m = &g_motor[id];
  if (value != 0)
  {
    m->forward = value > 0;
    MotorPort_SetDirection(id, m->forward);
  }
  MotorPort_SetDuty(id, (uint16_t)(value < 0 ? -value : value));
  m->applied = value;
}
Motor_Result Motor_Init(void)
{
  if (g_ready) { return MOTOR_OK; }
  uint32_t clock = HAL_RCC_GetPCLK2Freq();
  if ((RCC->CFGR & RCC_CFGR_PPRE2) != 0U) { clock *= 2U; }
  if (htim1.Instance != TIM1 || htim1.State != HAL_TIM_STATE_READY ||
      TIM1->PSC != 71U || TIM1->ARR != 499U || TIM1->RCR != 0U ||
      (TIM1->SMCR & TIM_SMCR_SMS) != 0U ||
      (TIM1->CR1 & (TIM_CR1_CMS | TIM_CR1_DIR)) != 0U ||
      clock != (TIM1->PSC + 1U) * (TIM1->ARR + 1U) * MOTOR_SAMPLE_HZ)
  {
    return MOTOR_ERR_HARDWARE;
  }
  if (MotorPort_Init() != 0) { return MOTOR_ERR_HARDWARE; }
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
  {
    g_speed[i] = (Motor_SpeedState){0};
    g_speed[i].previous_count = MotorPort_EncoderCount(i);
    g_speed[i].kp = MOTOR_SPEED_KP_MILLI;
    g_speed[i].ki = MOTOR_SPEED_KI_MILLI;
    g_motor[i].forward = 1U;
    g_motor[i].applied = g_motor[i].pending = 0;
    g_motor[i].reversing = g_motor[i].settling = false;
  }
  g_window_index = g_control_ticks = g_display_ticks = 0U;
  __HAL_TIM_SET_COUNTER(&htim1, 0U);
  __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);
  HAL_NVIC_ClearPendingIRQ(TIM1_UP_IRQn);
  g_ready = true;
  if (HAL_TIM_Base_Start_IT(&htim1) != HAL_OK)
  {
    g_ready = false;
    return MOTOR_ERR_HARDWARE;
  }
  return MOTOR_OK;
}
/* 仅由已校验参数且持有临界区的前台入口，或 TIM1 控制中断调用。 */
static void set_output(uint8_t id, int16_t value)
{
  Motor_State *m = &g_motor[id];
  if (value == 0)
  {
    /* 停止后仍保留归零间隔，立即请求反转不能绕过等待。 */
    if (m->applied != 0 && !m->reversing)
    {
      m->apply_at = HAL_GetTick() + MOTOR_REVERSE_WAIT_MS;
      m->settling = true;
    }
    m->pending = 0;
    apply(id, 0);
    m->reversing = false;
  }
  else if (m->reversing)
  {
    m->pending = value;
  }
  else if ((value > 0) != m->forward &&
           (m->applied != 0 || m->settling))
  {
    if (m->applied != 0)
    {
      m->apply_at = HAL_GetTick() + MOTOR_REVERSE_WAIT_MS;
      m->settling = true;
    }
    apply(id, 0);
    m->pending = value;
    m->reversing = true;
  }
  else { apply(id, value); }
}
Motor_Result Motor_SetOutput(Motor_Id id, int16_t value)
{
  if (!valid(id) || value < -1000 || value > 1000) { return MOTOR_ERR_PARAM; }
  if (!g_ready) { return MOTOR_ERR_NOT_READY; }
  uint32_t saved = __get_PRIMASK();
  __disable_irq();
  g_speed[id].enabled = false;
  g_speed[id].target = g_speed[id].output_milli = g_speed[id].previous_error = 0;
  g_speed[id].pwm_target = 0;
  set_output((uint8_t)id, value);
  __set_PRIMASK(saved);
  return MOTOR_OK;
}
static void drive_tick(void)
{
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
  {
    if (g_motor[i].settling && (int32_t)(HAL_GetTick() - g_motor[i].apply_at) >= 0)
    {
      if (g_motor[i].reversing) { apply(i, g_motor[i].pending); }
      g_motor[i].reversing = g_motor[i].settling = false;
    }
  }
}
Motor_Result Motor_Stop(Motor_Id id) { return Motor_SetOutput(id, 0); }
void Motor_StopAll(void)
{
  (void)Motor_Stop(MOTOR_1);
  (void)Motor_Stop(MOTOR_2);
}
int16_t Motor_GetOutput(Motor_Id id)
{
  return valid(id) ? g_motor[id].applied : 0;
}
Motor_Result Motor_ReadEncoderCount(Motor_Id id, uint16_t *count)
{
  if (!valid(id) || count == NULL) { return MOTOR_ERR_PARAM; }
  if (!g_ready) { return MOTOR_ERR_NOT_READY; }
  *count = MotorPort_EncoderCount((uint8_t)id);
  return MOTOR_OK;
}
int8_t Motor_GetDirection(Motor_Id id)
{
  return valid(id) ? (g_motor[id].forward ? 1 : -1) : 0;
}

/* 增量 PI；用 64 位中间积避免定点乘法溢出，仅状态使用 32 位。 */
static int32_t limit_output(int64_t value)
{
  if (value > 1000000) { return 1000000; }
  if (value < -1000000) { return -1000000; }
  return (int32_t)value;
}
static void speed_control(uint8_t id)
{
  Motor_SpeedState *s = &g_speed[id];
  if (!s->enabled) { return; }
  int32_t error = s->target - s->speed_milli;
  if (g_motor[id].settling)
  {
    /* 换向等待不累积 PI 输出，避免等待期间积累饱和。 */
    s->previous_error = error;
    s->output_milli = s->pwm_target = 0;
    return;
  }
  int64_t proportional = (int64_t)s->kp * (error - s->previous_error) / 1000;
  int64_t integral = (int64_t)s->ki * error / (int32_t)(1000U * MOTOR_CONTROL_HZ); /* Ki 按秒配置。 */
  int32_t base = limit_output(s->output_milli + proportional);
  if ((base == 1000000 && error > 0) || (base == -1000000 && error < 0))
  {
    integral = 0;
  }
  s->output_milli = limit_output((int64_t)base + integral);
  s->previous_error = error;
  s->pwm_target = (int16_t)(s->output_milli / 1000);
  set_output(id, s->pwm_target);
}
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim != &htim1 || !g_ready) { return; }
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
  {
    Motor_SpeedState *s = &g_speed[i];
    uint16_t now = MotorPort_EncoderCount(i);
    uint16_t difference = (uint16_t)(now - s->previous_count);
    int32_t delta = (difference < 32768U ? (int32_t)difference : (int32_t)difference - 65536) *
        MotorPort_Binding(i)->encoder_sign;
    s->previous_count = now;
    s->total += delta;
    s->sum += delta - s->window[g_window_index];
    s->window[g_window_index] = delta;
    s->speed_milli = s->sum * 1000 / (int32_t)(4U * MOTOR_SPEED_WINDOW_TICKS);
    s->display_sum += delta;
  }
  if (++g_window_index == MOTOR_SPEED_WINDOW_TICKS) { g_window_index = 0U; }
  if (++g_display_ticks == MOTOR_DISPLAY_WINDOW_TICKS)
  {
    for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
    {
      g_speed[i].display_counts = g_speed[i].display_sum;
      g_speed[i].display_sum = 0;
    }
    g_display_ticks = 0U;
  }
  if (++g_control_ticks == MOTOR_CONTROL_DIVIDER)
  {
    g_control_ticks = 0U;
    drive_tick();
    for (uint8_t i = 0U; i < MOTOR_COUNT; i++) { speed_control(i); }
  }
}
Motor_Result Motor_SetSpeed(Motor_Id id, int32_t target_milli)
{
  if (!valid(id) || target_milli < -MOTOR_SPEED_TARGET_MAX_MILLI ||
      target_milli > MOTOR_SPEED_TARGET_MAX_MILLI) { return MOTOR_ERR_PARAM; }
  if (!g_ready) { return MOTOR_ERR_NOT_READY; }
  if (target_milli == 0) { return Motor_Stop(id); }
  uint32_t saved = __get_PRIMASK();
  __disable_irq();
  Motor_SpeedState *s = &g_speed[id];
  if (!s->enabled || ((target_milli > 0) != (s->target > 0)))
  {
    set_output((uint8_t)id, 0);
    s->previous_error = s->output_milli = 0;
    s->pwm_target = 0;
  }
  s->target = target_milli;
  s->enabled = true;
  __set_PRIMASK(saved);
  return MOTOR_OK;
}
Motor_Result Motor_SetSpeedGains(Motor_Id id, int32_t kp_milli, int32_t ki_milli)
{
  if (!valid(id) || kp_milli < 0 || kp_milli > 1000000 ||
      ki_milli < 0 || ki_milli > 100000000) { return MOTOR_ERR_PARAM; }
  if (!g_ready) { return MOTOR_ERR_NOT_READY; }
  uint32_t saved = __get_PRIMASK();
  __disable_irq();
  g_speed[id].kp = kp_milli;
  g_speed[id].ki = ki_milli;
  g_speed[id].previous_error = g_speed[id].target - g_speed[id].speed_milli;
  g_speed[id].output_milli = g_motor[id].applied * 1000;
  __set_PRIMASK(saved);
  return MOTOR_OK;
}
Motor_Result Motor_GetSpeedSample(Motor_Id id, Motor_SpeedSample *out)
{
  if (!valid(id) || out == NULL) { return MOTOR_ERR_PARAM; }
  if (!g_ready) { return MOTOR_ERR_NOT_READY; }
  uint32_t saved = __get_PRIMASK();
  __disable_irq();
  out->total_counts = g_speed[id].total;
  out->speed_milli = g_speed[id].speed_milli;
  out->display_counts = g_speed[id].display_counts;
  out->target_milli = g_speed[id].target;
  out->pwm_target = g_speed[id].pwm_target;
  out->enabled = g_speed[id].enabled;
  __set_PRIMASK(saved);
  return MOTOR_OK;
}
