#ifndef DRONE_BODY_H
#define DRONE_BODY_H

typedef struct {
    float pos[3];       // X, Y, Z (NED: Down is positive)
    float vel[3];       // X, Y, Z (m/s)
    float acc[3];       // X, Y, Z (m/s^2)
    float quat[4];      // W, X, Y, Z
    float omega[3];     // Roll, Pitch, Yaw rates (rad/s)
} DroneBody;

void drone_body_init(DroneBody* drone);

// Takes the 4 localized thrusts and the 4 localized drag torques
void drone_body_step(DroneBody* drone, const float thrust[4], const float torque[4], float dt);

void drone_body_get_imu(DroneBody* drone, float gyro[3], float accel[3], float quat[4]);

#endif