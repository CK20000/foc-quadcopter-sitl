#include "propulsion.h"
#include <stdio.h>
#include <stdlib.h>
#include <dlfcn.h>
#include <math.h>
#include "foc_core.h"

// Function pointers for the .so files
void* (*sim_create[NUM_MOTORS])(uint32_t, float*);
void  (*sim_run[NUM_MOTORS])(void*, int);
void  (*sim_set_throttle[NUM_MOTORS])(void*, float);
float (*sim_get_omega[NUM_MOTORS])(void*);
void  (*sim_set_vbus_override[NUM_MOTORS])(void*, float);
float (*sim_get_idc[NUM_MOTORS])(void*);

// RENAMED to foc_get_state_arr to avoid conflict with foc_core.h
DriveState (*foc_get_state_arr[NUM_MOTORS])(void);

static void* libs[NUM_MOTORS];
static void* foc[NUM_MOTORS];
static float* buffers[NUM_MOTORS];

// Motor Directions: [0=CCW, 1=CW, 2=CCW, 3=CW]
static const int MOTOR_DIR[NUM_MOTORS] = {-1, 1, 1, -1};

int propulsion_init(void) {
    for (int i = 0; i < NUM_MOTORS; i++) {
        char path[64];
        sprintf(path, "./bin/foc_sim_%d.so", i);
        libs[i] = dlopen(path, RTLD_NOW | RTLD_LOCAL);
        if (!libs[i]) {
            printf("Error loading %s: %s\n", path, dlerror());
            return -1;
        }

        sim_create[i] = dlsym(libs[i], "sim_create");
        sim_run[i] = dlsym(libs[i], "sim_run");
        sim_set_throttle[i] = dlsym(libs[i], "sim_set_throttle");
        sim_get_omega[i] = dlsym(libs[i], "sim_get_omega");
        sim_set_vbus_override[i] = dlsym(libs[i], "sim_set_vbus_override");
        sim_get_idc[i] = dlsym(libs[i], "sim_get_idc");

        // Using the renamed pointer array here
        foc_get_state_arr[i] = dlsym(libs[i], "foc_get_state");

        buffers[i] = malloc(1440 * 15 * sizeof(float));
        foc[i] = sim_create[i](42 + i, buffers[i]);
        sim_set_throttle[i](foc[i], 0.0f);
    }
    return 0;
}

void propulsion_step(float dshot_in[NUM_MOTORS], PropulsionState* out) {
    float total_current = 0;

    for (int i = 0; i < NUM_MOTORS; i++) {
        out->dshot[i] = dshot_in[i];

        // No slew limiting here. Betaflight's raw DShot goes straight to
        // the FOC firmware. Any rate limiting belongs in foc_core.c so the
        // SIL honestly tests the real firmware's behaviour, not a band-aid.
        // The clamp below is input validation only (DShot is 0..1 by spec).
        float cmd = dshot_in[i];
        if (cmd < 0.0f) cmd = 0.0f;
        if (cmd > 1.0f) cmd = 1.0f;

        sim_set_throttle[i](foc[i], cmd);
        sim_run[i](foc[i], 6);

        float omega_e = fabsf(sim_get_omega[i](foc[i]));
        out->rpm_mech[i] = omega_e / POLE_PAIRS;

        float w2 = out->rpm_mech[i] * out->rpm_mech[i];
        out->thrust[i] = K_THRUST_REAL * w2;
        out->torque[i] = K_DRAG_TORQUE * w2 * MOTOR_DIR[i];

        out->state[i] = foc_get_state_arr[i]();
        out->idc[i] = sim_get_idc[i](foc[i]);

        total_current += out->rpm_mech[i] * 0.007f;
    }

    out->v_bus = V_BUS_OC - (total_current * R_BATT);
    if (out->v_bus < 10.0f) out->v_bus = 10.0f;

    for (int i = 0; i < NUM_MOTORS; i++) {
        sim_set_vbus_override[i](foc[i], out->v_bus);
    }
}

void propulsion_destroy(void) {
    for (int i = 0; i < NUM_MOTORS; i++) {
        if (foc[i]) free(buffers[i]);
        if (libs[i]) dlclose(libs[i]);
    }
}