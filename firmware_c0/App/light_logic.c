#include "light_logic.h"
static uint32_t clamp(uint32_t x) { return x > 4095 ? 4095 : x; }
uint32_t light_duty(uint32_t adc, uint8_t mode) { return mode ? 500 : clamp(adc)*1000u/4095u; }
uint32_t light_mv(uint32_t adc) { return clamp(adc)*3300u/4095u; }
int light_button_ready(uint32_t now, uint32_t last) { return now-last >= 200u; }
