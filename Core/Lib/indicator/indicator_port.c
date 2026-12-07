#include "indicator_port.h"
#include "main.h"

void IndicatorPort_SetLED(bool on)
{
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void IndicatorPort_SetBuzzer(bool on)
{
  /* 有源蜂鸣器，高电平持续鸣叫，不需要 PWM。 */
  HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}
