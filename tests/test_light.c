#include <assert.h>
#include <stdio.h>
#include "light_logic.h"
int main(void) {
 assert(light_duty(0,0)==0); assert(light_duty(4095,0)==1000); assert(light_duty(2048,0)==500); assert(light_duty(5000,0)==1000); assert(light_duty(0,1)==500); assert(light_mv(4095)==3300); assert(light_mv(0)==0); assert(light_mv(2048)==1650); assert(!light_button_ready(199,0)); assert(light_button_ready(200,0)); assert(light_button_ready(100,UINT32_MAX-100)); puts("PASS: 11 assertions"); return 0; }
