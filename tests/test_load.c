// Exercise both senses of rotor motion and startup/stall friction without
// changing the firmware or forcing its fault state.
#include "plant_c.h"
#include <math.h>
#include <stdio.h>

int main(void) {
    for (int sign = -1; sign <= 1; sign += 2) {
        PlantState coast = {0};
        plant_init(&coast, 42);
        coast.omega = sign*500.f*coast.POLE_PAIRS;
        PlantState light = coast, hard = coast;
        light.contact_nm = .5f;
        hard.contact_nm = 1000.f;
        plant_step(&coast, 885, 885, 885);
        plant_step(&light, 885, 885, 885);
        plant_step(&hard, 885, 885, 885);
        if (fabsf(light.omega) >= fabsf(coast.omega) || light.omega*sign < 0 ||
            fabsf(light.resisted_nm - .5f) > 1e-4f || coast.resisted_nm != 0 ||
            hard.omega != 0 || hard.stall || hard.resisted_nm > 1000.f) return 1;
        hard.contact_nm = 0;
        plant_step(&hard, 885, 885, 885);
        if (hard.resisted_nm != 0 || hard.omega == 0) return 2;
    }
    puts("PASS shaft friction in both senses, impulse cap, release");
    return 0;
}
