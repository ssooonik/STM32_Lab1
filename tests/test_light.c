#include <assert.h>
#include <stdio.h>
#include "light_logic.h"

static void capture_vectors(void) {
    const uint32_t vectors[][4] = {
        {2050, 0, 1652, 50},
        {4095, 0, 3300, 100},
        {364,  0, 293,  8},
        {1849, 0, 1490, 45},
        {2746, 0, 2212, 67},
        {4095, 1, 3300, 50},
        {0,    1, 0,    50}
    };
    for (unsigned i = 0; i < 7; i++) {
        assert(light_mv(vectors[i][0]) == vectors[i][2]);
        assert(light_duty(vectors[i][0],
               vectors[i][1])/10 == vectors[i][3]);
    }
}

int main(void) {
 assert(light_duty(0,0)==0); assert(light_duty(4095,0)==1000); assert(light_duty(2048,0)==500); assert(light_duty(5000,0)==1000); assert(light_duty(0,1)==500); assert(light_mv(4095)==3300); assert(light_mv(0)==0); assert(light_mv(2048)==1650); assert(!light_button_ready(199,0)); assert(light_button_ready(200,0)); assert(light_button_ready(100,UINT32_MAX-100)); capture_vectors(); puts("PASS: 25 assertions"); return 0; }
