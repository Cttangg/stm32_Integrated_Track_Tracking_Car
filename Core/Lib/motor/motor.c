#include "motor.h"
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
static bool g_ready;
static uint16_t g_encoder_previous[MOTOR_COUNT];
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
  if (MotorPort_Init() != 0) { return MOTOR_ERR_HARDWARE; }
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
  {
    g_encoder_previous[i] = MotorPort_EncoderCount(i);
    g_motor[i].forward = 1U;
    g_motor[i].applied = g_motor[i].pending = 0;
    g_motor[i].reversing = g_motor[i].settling = false;
  }
  g_ready = true;
  return MOTOR_OK;
}
Motor_Result Motor_SetOutput(Motor_Id id, int16_t value)
{
  uint32_t saved;
  Motor_State *m;
  if (!valid(id) || value < -1000 || value > 1000) { return MOTOR_ERR_PARAM; }
  if (!g_ready) { return MOTOR_ERR_NOT_READY; }
  saved = __get_PRIMASK();
  __disable_irq();
  m = &g_motor[id];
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
  __set_PRIMASK(saved);
  return MOTOR_OK;
}
void Motor_Task(void)
{
  uint32_t saved;
  if (!g_ready) { return; }
  saved = __get_PRIMASK();
  __disable_irq();
  for (uint8_t i = 0U; i < MOTOR_COUNT; i++)
  {
    if (g_motor[i].settling && (int32_t)(HAL_GetTick() - g_motor[i].apply_at) >= 0)
    {
      if (g_motor[i].reversing) { apply(i, g_motor[i].pending); }
      g_motor[i].reversing = g_motor[i].settling = false;
    }
  }
  __set_PRIMASK(saved);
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
const Motor_Binding *Motor_GetBinding(Motor_Id id)
{
  return valid(id) ? MotorPort_Binding((uint8_t)id) : NULL;
}

Motor_Result Motor_ReadEncoderCount(Motor_Id id, uint16_t *count)
{
  if (!valid(id) || count == NULL) { return MOTOR_ERR_PARAM; }
  if (!g_ready) { return MOTOR_ERR_NOT_READY; }
  *count = MotorPort_EncoderCount((uint8_t)id);
  return MOTOR_OK;
}
Motor_Result Motor_ReadEncoderDelta(Motor_Id id, int32_t *delta)
{
  uint32_t saved;
  uint16_t now, difference;
  int32_t signed_delta;
  if (!valid(id) || delta == NULL) { return MOTOR_ERR_PARAM; }
  if (!g_ready) { return MOTOR_ERR_NOT_READY; }
  saved = __get_PRIMASK();
  __disable_irq();
  now = MotorPort_EncoderCount((uint8_t)id);
  difference = (uint16_t)(now - g_encoder_previous[id]);
  g_encoder_previous[id] = now;
  __set_PRIMASK(saved);
  signed_delta = difference < 32768U ? (int32_t)difference : (int32_t)difference - 65536;
  *delta = signed_delta * MotorPort_Binding((uint8_t)id)->encoder_sign;
  return MOTOR_OK;
}
Motor_Result Motor_ResetEncoderDelta(Motor_Id id)
{
  uint32_t saved;
  if (!valid(id)) { return MOTOR_ERR_PARAM; }
  if (!g_ready) { return MOTOR_ERR_NOT_READY; }
  saved = __get_PRIMASK();
  __disable_irq();
  g_encoder_previous[id] = MotorPort_EncoderCount((uint8_t)id);
  __set_PRIMASK(saved);
  return MOTOR_OK;
}

int8_t Motor_GetDirection(Motor_Id id)
{
  return valid(id) ? (g_motor[id].forward ? 1 : -1) : 0;
}
