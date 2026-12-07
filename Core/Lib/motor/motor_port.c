#include "motor_port.h"
#include "motor_config.h"
#include <stddef.h>

/* CubeMX 负责初始化与 GPIO/MSP 配置；驱动仅验证、启动和读写。 */
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;
static TIM_HandleTypeDef *const g_encoder[2] = {&htim2, &htim3};
static uint32_t g_period_counts;
static const Motor_Binding g_binding[2] =
{
  {TIM4, TIM_CHANNEL_4, GPIOB, PWM1_Pin, DIR1_GPIO_Port, DIR1_Pin,
   MOTOR1_FORWARD_DIR_HIGH, TIM2, GPIOA, GPIO_PIN_0, GPIOA, GPIO_PIN_1, MOTOR1_ENCODER_SIGN},
  {TIM4, TIM_CHANNEL_3, GPIOB, PWM2_Pin, DIR2_GPIO_Port, DIR2_Pin,
   MOTOR2_FORWARD_DIR_HIGH, TIM3, GPIOA, GPIO_PIN_6, GPIOA, GPIO_PIN_7, MOTOR2_ENCODER_SIGN}
};

const Motor_Binding *MotorPort_Binding(uint8_t id)
{
  return id < 2U ? &g_binding[id] : NULL;
}
void MotorPort_SetDuty(uint8_t id, uint16_t permille)
{
  __HAL_TIM_SET_COMPARE(&htim4, g_binding[id].pwm_channel,
      g_period_counts * permille / 1000U);
}
void MotorPort_SetDirection(uint8_t id, uint8_t forward)
{
  const Motor_Binding *b = &g_binding[id];
  uint8_t high = forward ? b->forward_dir_high : !b->forward_dir_high;
  HAL_GPIO_WritePin(b->dir_port, b->dir_pin, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}
uint16_t MotorPort_EncoderCount(uint8_t id)
{
  return (uint16_t)__HAL_TIM_GET_COUNTER(g_encoder[id]);
}
static void stop_channels(void)
{
  (void)HAL_TIM_PWM_Stop(&htim4, TIM_CHANNEL_3);
  (void)HAL_TIM_PWM_Stop(&htim4, TIM_CHANNEL_4);
  (void)HAL_TIM_Encoder_Stop(&htim2, TIM_CHANNEL_ALL);
  (void)HAL_TIM_Encoder_Stop(&htim3, TIM_CHANNEL_ALL);
}
int MotorPort_Init(void)
{
  uint32_t timer_clock = HAL_RCC_GetPCLK1Freq();
  if ((RCC->CFGR & RCC_CFGR_PPRE1) != 0U)
  {
    timer_clock *= 2U;
  }
  /* 检查实际生成的寄存器配置，不再覆盖 CubeMX 的 PSC/ARR。 */
  if (htim4.Instance != TIM4 || htim4.State != HAL_TIM_STATE_READY ||
      TIM4->PSC != 0U || TIM4->ARR >= 65536U ||
      timer_clock % MOTOR_PWM_FREQUENCY_HZ != 0U ||
      TIM4->ARR + 1U != timer_clock / MOTOR_PWM_FREQUENCY_HZ ||
      (TIM4->CR1 & (TIM_CR1_CMS | TIM_CR1_DIR)) != 0U ||
      (TIM4->CCMR2 & (TIM_CCMR2_OC3M | TIM_CCMR2_OC4M)) !=
          ((TIM_OCMODE_PWM1 << 0U) | (TIM_OCMODE_PWM1 << 8U)) ||
      (TIM4->CCER & (TIM_CCER_CC3P | TIM_CCER_CC4P)) != 0U)
  {
    return -1;
  }
  for (uint8_t i = 0U; i < 2U; i++)
  {
    TIM_TypeDef *timer = g_binding[i].encoder_timer;
    if (g_encoder[i]->Instance != timer || g_encoder[i]->State != HAL_TIM_STATE_READY ||
        timer->PSC != 0U || timer->ARR != 65535U ||
        (timer->SMCR & TIM_SMCR_SMS) != TIM_ENCODERMODE_TI12 ||
        (timer->CCMR1 & (TIM_CCMR1_CC1S | TIM_CCMR1_CC2S)) !=
            (TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_0))
    {
      return -1;
    }
  }
  g_period_counts = TIM4->ARR + 1U;
  for (uint8_t i = 0U; i < 2U; i++)
  {
    MotorPort_SetDuty(i, 0U);
    MotorPort_SetDirection(i, 1U);
    __HAL_TIM_SET_COUNTER(g_encoder[i], 0U);
    if (HAL_TIM_Encoder_Start(g_encoder[i], TIM_CHANNEL_ALL) != HAL_OK)
    {
      stop_channels();
      return -1;
    }
  }
  /* 一次更新使零占空比装载到活动寄存器，再启用 PWM 输出。 */
  TIM4->EGR = TIM_EGR_UG;
  if (HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4) != HAL_OK ||
      HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3) != HAL_OK)
  {
    stop_channels();
    return -1;
  }
  return 0;
}
