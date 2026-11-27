#ifndef APP_LED_H
#define APP_LED_H

#include "stm32f4xx_hal.h"

void AppLed_Init(ADC_HandleTypeDef *adc);
void AppLed_Update(void);

#endif
