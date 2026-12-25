#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct { double timestamp; uint16_t channels[16]; } RcPacket;
typedef struct {
    double timestamp, gyro[3], accel[3], quat[4], velocity[3], position[3], pressure;
} ImuPacket;

int io_init(void);
int io_read_dshot(float motors[4]);
void io_send_rc_raw(RcPacket *rc);
int io_send_imu(const ImuPacket *imu);
void io_close(void);

#ifdef __cplusplus
}
#endif
