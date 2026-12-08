#ifndef MOTOR_PORT_H
#define MOTOR_PORT_H

#include "main.h"
#include <stdint.h>

typedef struct
{
  TIM_TypeDef *pwm_timer;
  uint32_t pwm_channel;
  GPIO_TypeDef *pwm_port;
  uint16_t pwm_pin;
  GPIO_TypeDef *dir_port;
  uint16_t dir_pin;
  uint8_t forward_dir_high;
  TIM_TypeDef *encoder_timer;
  GPIO_TypeDef *encoder_a_port;
  uint16_t encoder_a_pin;
  GPIO_TypeDef *encoder_b_port;
  uint16_t encoder_b_pin;
  int8_t encoder_sign;
} Motor_Binding;

const Motor_Binding *MotorPort_Binding(uint8_t id);
int MotorPort_Init(void);
int MotorPort_StartSampleTimer(void);
uint16_t MotorPort_EncoderCount(uint8_t id);
void MotorPort_SetDuty(uint8_t id, uint16_t permille);
void MotorPort_SetDirection(uint8_t id, uint8_t forward);

#endif
