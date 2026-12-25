#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum { NUM_MOTORS = 4, CYCLES_PER_STEP = 6, SCOPE_COLS = 15 };
#define K_THRUST_REAL 5.4e-6f
#define K_DRAG_TORQUE 1.2e-7f
#define PACK_OC_V      25.2f
#define PACK_R_OHM        0.020f

// BF port 9002 in this build: RR, FR, RL, FL. Positive spin is CCW
// seen from above (+Z). Airframe yaw reaction is opposite to spin.
extern const int spin_sign[NUM_MOTORS];
typedef struct {
    float dshot[4], omega[4], rpm[4], thrust[4], torque[4];
    float load[4], resisted[4];
    float idc[4], bus[4], v_bus;
    float phase[4][3];  // U,V as seen by FOC at end of tick, W=-U-V
    int state[4];
    uint32_t fault_mask;
} PropulsionState;

int propulsion_init(void);
int propulsion_step(const float command[4], const float load[4], PropulsionState *out);
const float *propulsion_scope(unsigned i);
void propulsion_destroy(void);

#ifdef __cplusplus
}
#endif
