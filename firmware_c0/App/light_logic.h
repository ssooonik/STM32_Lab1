#pragma once
#include <stdint.h>
uint32_t light_duty(uint32_t adc, uint8_t mode);
uint32_t light_mv(uint32_t adc);
int light_button_ready(uint32_t now, uint32_t last);
