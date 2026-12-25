// Test-only instrumented copy of the original loop. The original body, motor
// conversion, four stock .so instances and packet semantics are left intact.
// Same AETR pilot script and scheduler as the new flight, not a test mixer.
#define _GNU_SOURCE
#include "reference/propulsion.c"
#include "reference/drone_body.h"
#include "rc_thread.h"
#include "trim.h"
#include <time.h>
#include <immintrin.h>

static uint64_t wall_ns(void) {
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    return (uint64_t)now.tv_sec*1000000000ULL + now.tv_nsec;
}

typedef struct {
    double time, height, vz, rc;
    double dshot[4], rpm[4], mag[4], adc[4][3];
    int state[4];
    unsigned faults;
} Row;

enum { BLOCKS = 1104, BATCH = 125 };
static Row samples[BLOCKS];

static int write_samples(const char *path) {
    FILE *f = fopen(path, "w");
    if (!f) return 1;
    fprintf(f, "seconds,z,vz,throttle,fault_ever");
    for (int i = 0; i < 4; ++i) {
        fprintf(f, ",m%d_command,m%d_rpm,m%d_mag,m%d_state,m%d_rms_u,m%d_rms_v,m%d_rms_w",
                i, i, i, i, i, i, i);
    }
    for (int b = 0; b < BLOCKS; ++b) {
        const Row *r = &samples[b];
        fprintf(f, "\n%.6f,%.9f,%.9f,%.0f,%u", r->time, r->height, r->vz, r->rc, r->faults);
        for (int i = 0; i < 4; ++i) {
            fprintf(f, ",%.8f,%.8f,%.8f,%d", r->dshot[i], r->rpm[i], r->mag[i], r->state[i]);
            for (int k = 0; k < 3; ++k) {
                fprintf(f, ",%.8f", sqrt(r->adc[i][k] / (6. * BATCH)));
            }
        }
    }
    fputc('\n', f);
    return fclose(f);
}

int main(int argc, char **argv) {
    if (argc != 2 || io_init() || propulsion_init() || rc_thread_start()) return 1;
    DroneBody body;
    drone_body_init(&body);
    PropulsionState prop = {0};
    float command[4] = {0};
    ImuPacket imu = {.pressure=101325.};
    uint64_t next = wall_ns();
    unsigned fault = 0;
    for (int t = 0; t < BLOCKS*BATCH; ++t) {
        uint64_t now = wall_ns();
        if (now > next + 20000000) next = now;
        while (now < next) {
            _mm_pause();
            now = wall_ns();
        }
        next += 125000;
        rc_set_tick(t);
        if (io_read_dshot(command) < 0) return 2;
        propulsion_step(command, &prop);
        drone_body_step(&body, prop.thrust, prop.torque, .000125f);
        float gyro[3], accel[3], quat[4];
        drone_body_get_imu(&body, gyro, accel, quat);
        imu.timestamp = now * 1.e-9;
        for (int i = 0; i < 3; ++i) {
            imu.gyro[i] = gyro[i];
            imu.accel[i] = accel[i];
        }
        for (int i = 0; i < 4; ++i) imu.quat[i] = quat[i];
        imu.position[2] = -body.pos[2];
        imu.velocity[2] = -body.vel[2];
        if (!io_send_imu(&imu)) return 3;
        Row *s = &samples[t/BATCH];
        s->time = (t+1)/8000.;
        s->height = -body.pos[2];
        s->vz = -body.vel[2];
        s->rc = rc_channel(2);
        for (int i = 0; i < 4; ++i) {
            s->dshot[i] = prop.dshot[i];
            s->rpm[i] = prop.rpm_mech[i] * RPM_PER_RAD_S;
            s->mag[i] = prop.idc[i];
            s->state[i] = prop.state[i];
            const float *frame = buffers[i];
            for (int k = 0; k < 6; ++k, frame += 15) {
                const double u = frame[6], v = frame[7];
                s->adc[i][0] += u*u;
                s->adc[i][1] += v*v;
                s->adc[i][2] += (u+v)*(u+v);
                if (frame[12] == 5) fault |= 1u << i;
            }
        }
        s->faults = fault;
    }
    rc_thread_stop();
    io_close();
    propulsion_destroy();
    return write_samples(argv[1]);
}
