#ifndef PROPULSION_H
#define PROPULSION_H

#include <stdint.h>

#define NUM_MOTORS 4
#define POLE_PAIRS 7.0f

// Aerodynamic & Electrical Constants (Matched to plant_c.c)
#define K_THRUST_REAL 5.4e-6f
#define K_DRAG_TORQUE 1.2e-7f // Must match PROP_LOAD in plant_c.c
#define V_BUS_OC      25.2f   // Open circuit battery voltage
#define R_BATT        0.020f  // Battery internal resistance

typedef struct {
    // State for telemetry
    float dshot[NUM_MOTORS];
    float rpm_mech[NUM_MOTORS];
    float thrust[NUM_MOTORS];
    float torque[NUM_MOTORS];
    int   state[NUM_MOTORS];
    float idc[NUM_MOTORS];
    float v_bus;
} PropulsionState;

// Initialize the 4 FOC .so files
int propulsion_init(void);

// Step the 4 FOCs and calculate localized forces
void propulsion_step(float dshot_in[NUM_MOTORS], PropulsionState* out);

// Cleanup
void propulsion_destroy(void);

#endif