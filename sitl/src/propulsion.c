#include "propulsion.h"
#include "foc_core.h"
#include "sim_bridge.h"
#include <dlfcn.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// As in the source array, not its contradictory comment. The source
// negated the yaw rate before sending the FDM packet. See frames.hh.
const int spin_sign[4] = {-1, +1, +1, -1};

typedef struct {
    void *lib;
    SimSession *session;
    SimSession *(*create)(uint32_t, float *);
    void (*destroy)(SimSession *);
    void (*set_throttle)(SimSession *, float);
    void (*set_load)(SimSession *, float);
    void (*set_bus)(SimSession *, float);
    void (*run)(SimSession *, int);
    float (*get_omega)(SimSession *);
    float (*get_idc)(SimSession *);
    float scope[CYCLES_PER_STEP * SCOPE_COLS];
} Engine;
static Engine engines[NUM_MOTORS];

void propulsion_destroy(void) {
    for (int i = 0; i < NUM_MOTORS; ++i) {
        Engine *e = engines + i;
        if (e->session) e->destroy(e->session);
        if (e->lib) dlclose(e->lib);
        memset(e, 0, sizeof(*e));
    }
}

#define RESOLVE(field, symbol) do { \
    e->field = dlsym(e->lib, #symbol); \
    if (!e->field) goto missing; \
} while (0)

int propulsion_init(void) {
    const char *dir = getenv("FOC_BIN");
    if (!dir) dir = "./build/bin";
    char path[4096];
    for (int i = 0; i < NUM_MOTORS; ++i) {
        Engine *e = engines + i;
        if (snprintf(path, sizeof(path), "%s/foc_sim_%d.so", dir, i) >= (int)sizeof(path)) goto fail;
        e->lib = dlopen(path, RTLD_NOW | RTLD_LOCAL);
        if (!e->lib) goto missing;
        for (int j = 0; j < i; ++j) {
            if (e->lib == engines[j].lib) {
                fprintf(stderr, "Motor %d aliases %d; shared FOC statics are invalid\n", i, j);
                goto fail;
            }
        }
        RESOLVE(create, sim_create);
        RESOLVE(destroy, sim_destroy);
        RESOLVE(set_throttle, sim_set_throttle);
        RESOLVE(set_load, sim_set_load);
        RESOLVE(set_bus, sim_set_vbus_override);
        RESOLVE(run, sim_run);
        RESOLVE(get_omega, sim_get_omega);
        RESOLVE(get_idc, sim_get_idc);
        e->session = e->create(42 + i, e->scope);
        if (!e->session) goto fail;
        e->set_throttle(e->session, 0.0f);
    }
    return 0;
missing:
    fprintf(stderr, "Cannot load %s: %s\n", path, dlerror());
fail:
    propulsion_destroy();
    return -1;
}

const float *propulsion_scope(unsigned i) { return engines[i].scope; }

int propulsion_step(const float command[4], const float load[4], PropulsionState *out) {
    float total_current = 0.0f;
    out->fault_mask = 0;
    for (int i = 0; i < NUM_MOTORS; ++i) {
        Engine *e = engines + i;
        if (!isfinite(command[i])) return -1;
        float cmd = command[i];
        if (cmd < 0.0f) cmd = 0.0f;
        if (cmd > 1.0f) cmd = 1.0f;
        out->dshot[i] = cmd;
        // No synthetic speed curve, slew limiter or recovery command.
        e->set_throttle(e->session, cmd);
        if (!isfinite(load[i]) || load[i] < 0) return -1;
        out->load[i] = load[i];
        e->set_load(e->session, load[i]);
        e->run(e->session, CYCLES_PER_STEP);
        out->resisted[i] = e->session->mean_resisted_nm;
        const float omega = e->get_omega(e->session) / 7.0f;
        out->omega[i] = omega;
        out->rpm[i] = fabsf(omega) * (60.0f / 6.28318530718f);
        const float w2 = omega * omega;
        out->thrust[i] = K_THRUST_REAL * w2;
        out->torque[i] = -spin_sign[i] * K_DRAG_TORQUE * w2;
        out->idc[i] = e->get_idc(e->session);  // legacy |i_alpha,beta|, NOT pack current
        const float *last = e->scope + (CYCLES_PER_STEP - 1) * SCOPE_COLS;
        out->state[i] = (int)last[12];
        out->phase[i][0] = last[6];
        out->phase[i][1] = last[7];
        out->phase[i][2] = -last[6] - last[7];
        out->bus[i] = last[14];
        for (int k = 0; k < CYCLES_PER_STEP; ++k) {
            if (e->scope[k * SCOPE_COLS + 12] == STATE_FAULT) out->fault_mask |= 1u << i;
        }
        if (!isfinite(out->thrust[i]) || !isfinite(out->idc[i]) || !isfinite(out->bus[i])) return -1;
        total_current += fabsf(omega) * 0.007f;
    }
    // Keep both the original shared speed proxy and the plant's local sag.
    out->v_bus = PACK_OC_V - total_current * PACK_R_OHM;
    if (out->v_bus < 10.0f) out->v_bus = 10.0f;
    for (int i = 0; i < NUM_MOTORS; ++i) {
        engines[i].set_bus(engines[i].session, out->v_bus);
    }
    return 0;
}
