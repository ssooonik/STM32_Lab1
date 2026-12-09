#include "light_adc.h"
void light_adc_init(void) {
 __HAL_RCC_GPIOA_CLK_ENABLE();
 GPIO_InitTypeDef g = {0}; g.Pin=GPIO_PIN_7; g.Mode=GPIO_MODE_OUTPUT_PP; g.Pull=GPIO_NOPULL; g.Speed=GPIO_SPEED_FREQ_LOW; HAL_GPIO_Init(GPIOA,&g); HAL_GPIO_WritePin(GPIOA,GPIO_PIN_7,GPIO_PIN_RESET);
}
int light_adc_read(ADC_HandleTypeDef *h, uint32_t *value) {
 int ok=0; HAL_GPIO_WritePin(GPIOA,GPIO_PIN_7,GPIO_PIN_SET);
 if(HAL_ADC_Start(h)==HAL_OK) { if(HAL_ADC_PollForConversion(h,100)==HAL_OK) { *value=HAL_ADC_GetValue(h); ok=1; } if(HAL_ADC_Stop(h)!=HAL_OK) ok=0; }
 HAL_GPIO_WritePin(GPIOA,GPIO_PIN_7,GPIO_PIN_RESET); return ok;
}
