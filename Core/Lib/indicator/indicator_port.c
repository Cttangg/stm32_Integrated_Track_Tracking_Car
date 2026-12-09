#include "indicator_port.h"
#include "main.h"

void IndicatorPort_SetLED(bool on)
{
  LED_GPIO_Port->BSRR = on ? (uint32_t)LED_Pin : ((uint32_t)LED_Pin << 16U);
}

void IndicatorPort_SetBuzzer(bool on)
{
  /* 有源蜂鸣器，高电平持续鸣叫，不需要 PWM。 */
  BUZZER_GPIO_Port->BSRR = on ? (uint32_t)BUZZER_Pin : ((uint32_t)BUZZER_Pin << 16U);
}
