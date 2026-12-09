#ifndef MOTOR_PORT_H
#define MOTOR_PORT_H

#include "main.h"
#include <stdint.h>

typedef struct
{
  uint32_t pwm_channel;
  GPIO_TypeDef *dir_port;
  TIM_TypeDef *encoder_timer;
  uint16_t dir_pin;
  uint8_t forward_dir_high;
  int8_t encoder_sign;
} Motor_Binding;

const Motor_Binding *MotorPort_Binding(uint8_t id);
int MotorPort_Init(void);
uint16_t MotorPort_EncoderCount(uint8_t id);
void MotorPort_SetDuty(uint8_t id, uint16_t permille);
void MotorPort_SetDirection(uint8_t id, uint8_t forward);

#endif
