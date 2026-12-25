#pragma once
#include <math.h>
#include <stdio.h>
#include <stdint.h>

// Repeatable, open-loop test stand. No actuator or position controller.
#define PRE_ROLL 16000
#define FREE_TICKS 8000
#define RPM_PER_RAD_S (60.0 / 6.283185307179586)

static inline void stand_input(int tick, const float trim[4], float command[4]) {
    for (int i = 0; i < 4; ++i) {
        command[i] = tick < 2000 ? 0.0f : tick < 9000 ? 0.055f : trim[i];
    }
}

typedef struct {
    double thrust, rpm, idc, vbus;
    double raw_sq[3], sense_sq[3];
    unsigned faults, unlocked;
} Meter;

// The old 15-float scope already contains all 6 subcycles. Decode it without
// modifying the legacy firmware, plant or propulsion implementation.
static inline void capture(Meter *m, const float *scope, double thrust,
                           double mechanical_radians_s, double magnitude, int free_run) {
    for (int k = 0; k < 6; ++k) {
        const float *s = scope + 15 * k;
        m->faults += s[12] == 5;
        if (!free_run) continue;
        m->unlocked += s[12] != 3;
        const double u = s[4], v = -0.5 * u - 0.8660254 * s[5];
        const double raw[3] = {u, v, -u - v};
        const double sense[3] = {s[6], s[7], -s[6] - s[7]};
        for (int j = 0; j < 3; ++j) {
            m->raw_sq[j] += raw[j] * raw[j];
            m->sense_sq[j] += sense[j] * sense[j];
        }
        m->vbus += s[14];
    }
    if (!free_run) return;
    m->rpm += mechanical_radians_s * RPM_PER_RAD_S;
    m->thrust += thrust;
    m->idc += magnitude;
}

static inline void summary(FILE *output, const float command[4], const Meter meters[4],
                           double dz, double vz, double roll_rate, double pitch_rate, double yaw_rate) {
    fprintf(output, "motor,cmd,thrust_N,rpm,mag_A,bus_V,u_A,v_A,w_A,adc_u_A,adc_v_A,adc_w_A,"
                    "fault_cycles,not_closed,dz_m,vz_m_s,wx,wy,wz\n");
    const double n = FREE_TICKS;
    for (int i = 0; i < 4; ++i) {
        const Meter *m = meters + i;
        fprintf(output, "%d,%.10g,%.10g,%.10g,%.10g,%.10g", i, command[i], m->thrust / n,
                m->rpm / n, m->idc / n, m->vbus / (6 * n));
        for (int j = 0; j < 3; ++j) fprintf(output, ",%.10g", sqrt(m->raw_sq[j] / (6 * n)));
        for (int j = 0; j < 3; ++j) fprintf(output, ",%.10g", sqrt(m->sense_sq[j] / (6 * n)));
        fprintf(output, ",%u,%u,%.10g,%.10g,%.10g,%.10g,%.10g\n", m->faults, m->unlocked,
                dz, vz, roll_rate, pitch_rate, yaw_rate);
    }
}
