#pragma once
#include "stm32c0xx_hal.h"
void light_adc_init(void);
int light_adc_read(ADC_HandleTypeDef *h, uint32_t *value);
