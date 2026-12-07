#include "indicator.h"
#include "indicator_port.h"

void Indicator_Init(void)
{
  LED_Set(false);
  Buzzer_Set(false);
}

void LED_Set(bool on)
{
  IndicatorPort_SetLED(on);
}

void Buzzer_Set(bool on)
{
  IndicatorPort_SetBuzzer(on);
}
