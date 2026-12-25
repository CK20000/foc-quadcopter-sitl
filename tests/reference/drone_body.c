#include "drone_body.h"
#include <math.h>
#include <string.h>

#define MASS 0.650f           // 650g drone
#define GRAVITY 9.80665f
#define ARM_LENGTH 0.115f
#define INERTIA 0.005f        // Moment of inertia
#define DRAG 0.25f            // Linear air resistance

void drone_body_init(DroneBody* drone) {
    memset(drone, 0, sizeof(DroneBody));
    drone->quat[0] = 1.0f; // Identity quaternion (level)
}

void drone_body_step(DroneBody* drone, const float thrust[4], const float torque[4], float dt) {
    // 1. Calculate Total Thrust
    float total_thrust = thrust[0] + thrust[1] + thrust[2] + thrust[3];

    // --- GROUND LOCK ---
    // If we are on the floor and thrust is less than weight, lock attitude
    int grounded = (drone->pos[2] >= -0.001f) && (total_thrust <= MASS * GRAVITY);

    if (grounded) {
        drone->omega[0] = drone->omega[1] = drone->omega[2] = 0.0f;
        drone->quat[0] = 1.0f; drone->quat[1] = drone->quat[2] = drone->quat[3] = 0.0f;
    } else {
        // 2. Calculate Roll and Pitch Moments (from Thrust differences)
        // Flipped Roll and Pitch to match Betaflight's mixer
        float torque_roll  = (thrust[2] + thrust[3]) - (thrust[0] + thrust[1]);
        float torque_pitch = (thrust[0] + thrust[2]) - (thrust[1] + thrust[3]);

        // 3. Calculate Yaw Moment (from the sum of the localized drag torques)
        float torque_yaw = torque[0] + torque[1] + torque[2] + torque[3];

        // 4. Integrate Angular Velocity
        drone->omega[0] += ((torque_roll * ARM_LENGTH) / INERTIA) * dt;
        drone->omega[1] += ((torque_pitch * ARM_LENGTH) / INERTIA) * dt;
        drone->omega[2] += (torque_yaw / INERTIA) * dt;

        // Aerodynamic damping (air resistance on the frame)
        drone->omega[0] -= (drone->omega[0] * 2.0f * dt);
        drone->omega[1] -= (drone->omega[1] * 2.0f * dt);
        drone->omega[2] -= (drone->omega[2] * 2.0f * dt);

        // 5. Integrate Quaternion
        float qw = drone->quat[0], qx = drone->quat[1], qy = drone->quat[2], qz = drone->quat[3];
        float wx = drone->omega[0], wy = drone->omega[1], wz = drone->omega[2];

        drone->quat[0] += 0.5f * (-qx*wx - qy*wy - qz*wz) * dt;
        drone->quat[1] += 0.5f * ( qw*wx + qy*wz - qz*wy) * dt;
        drone->quat[2] += 0.5f * ( qw*wy - qx*wz + qz*wx) * dt;
        drone->quat[3] += 0.5f * ( qw*wz + qx*wy - qy*wx) * dt;

        float norm = sqrtf(drone->quat[0]*drone->quat[0] + drone->quat[1]*drone->quat[1] +
                           drone->quat[2]*drone->quat[2] + drone->quat[3]*drone->quat[3]);
        for(int i=0; i<4; i++) drone->quat[i] /= norm;
    }

    // 6. Calculate World Accelerations
    float qw = drone->quat[0], qx = drone->quat[1], qy = drone->quat[2], qz = drone->quat[3];
    float thrust_x = 2.0f * (qx*qz + qw*qy) * total_thrust;
    float thrust_y = 2.0f * (qy*qz - qw*qx) * total_thrust;
    float thrust_z = (1.0f - 2.0f*(qx*qx + qy*qy)) * total_thrust;

    float acc_x = -(thrust_x / MASS) - (DRAG * drone->vel[0]);
    float acc_y = -(thrust_y / MASS) - (DRAG * drone->vel[1]);
    float acc_z = GRAVITY - (thrust_z / MASS) - (DRAG * drone->vel[2]);

    // 7. Integrate Position and Velocity
    drone->vel[0] += acc_x * dt;
    drone->vel[1] += acc_y * dt;
    drone->vel[2] += acc_z * dt;

    drone->pos[0] += drone->vel[0] * dt;
    drone->pos[1] += drone->vel[1] * dt;
    drone->pos[2] += drone->vel[2] * dt;

    // 8. Ground Plane Clamp
    if (drone->pos[2] > 0.0f) {
        drone->pos[2] = 0.0f;
        if (drone->vel[2] > 0.0f) drone->vel[2] = 0.0f;
        if (acc_z > 0.0f) acc_z = 0.0f;
    }

    drone->acc[0] = acc_x;
    drone->acc[1] = acc_y;
    drone->acc[2] = acc_z;
}

void drone_body_get_imu(DroneBody* drone, float gyro[3], float accel[3], float quat[4]) {
    // 1. Gyro: Flip Pitch (Y) and Yaw (Z) for FLU frame
    gyro[0] = drone->omega[0];
    gyro[1] = -drone->omega[1];
    gyro[2] = -drone->omega[2];

    // 2. Quaternion: Flip Pitch (Y) and Yaw (Z) for FLU frame
    quat[0] = drone->quat[0];
    quat[1] = drone->quat[1];
    quat[2] = -drone->quat[2];
    quat[3] = -drone->quat[3];

    // 3. Accelerometer: Rotate Gravity into the Body Frame (FLU)
    float qw = drone->quat[0], qx = drone->quat[1], qy = drone->quat[2], qz = drone->quat[3];

    // Gravity vector in world frame is (0, 0, -9.81)
    float ax = -2.0f * GRAVITY * (qx*qz - qw*qy);
    float ay = -2.0f * GRAVITY * (qy*qz + qw*qx);
    float az = -GRAVITY * (1.0f - 2.0f*(qx*qx + qy*qy));

    // Apply FLU flips to Accel (Betaflight expects +9.81 on Z at rest)
    accel[0] = ax;
    accel[1] = -ay;
    accel[2] = -az;
}