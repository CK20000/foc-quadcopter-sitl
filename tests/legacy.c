// The stock source has no scope accessor. Compile it unmodified in this
// translation unit, so the bench can read its private 6 x 15 scope buffers.
#include "reference/propulsion.c"
#include "reference/drone_body.h"
#include "trim.h"

int main(int argc, char **argv) {
    if (argc != 5) return 2;
    float trim[4], cmd[4];
    for (int i = 0; i < 4; ++i) trim[i] = strtof(argv[i+1], NULL);
    if (propulsion_init()) return 3;
    Meter meters[4] = {0};
    PropulsionState prop = {0};
    DroneBody body;
    drone_body_init(&body);
    body.pos[2] = -3.0f;
    for (int t = 0; t < PRE_ROLL + FREE_TICKS; ++t) {
        stand_input(t, trim, cmd);
        propulsion_step(cmd, &prop);
        int released = t >= PRE_ROLL;
        for (int i = 0; i < 4; ++i) {
            capture(&meters[i], buffers[i], prop.thrust[i], prop.rpm_mech[i], prop.idc[i], released);
        }
        if (released) drone_body_step(&body, prop.thrust, prop.torque, 0.000125f);
    }
    summary(stdout, trim, meters, -body.pos[2] - 3., -body.vel[2],
            body.omega[0], body.omega[1], -body.omega[2]);
    propulsion_destroy();
    return 0;
}
