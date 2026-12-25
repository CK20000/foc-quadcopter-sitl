#define _GNU_SOURCE
#include "io.h"
#include <arpa/inet.h>
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

static int motor = -1, imu = -1, radio = -1;
static struct sockaddr_in endpoint(unsigned port) {
    struct sockaddr_in a = {.sin_family = AF_INET, .sin_port = htons(port)};
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    return a;
}

static int open_socket(void) {
    return socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
}

int io_init(void) {
    struct sockaddr_in port = endpoint(9002);
    motor = open_socket();
    imu = open_socket();
    radio = open_socket();
    if (motor < 0 || imu < 0 || radio < 0 ||
        bind(motor, (struct sockaddr *)&port, sizeof(port)) != 0) {
        perror("loopback UDP 9002");
        io_close();
        return -1;
    }
    return 0;
}

int io_read_dshot(float out[4]) {
    int received = 0;
    // Bounded latest-value read: short, extra-long and NaN packets are invalid.
    // Use MSG_TRUNC so a larger packet is not accepted as a four-float one.
    for (int n = 0; n < 32; ++n) {
        float cmd[4];
        ssize_t count = recv(motor, cmd, sizeof(cmd), MSG_DONTWAIT | MSG_TRUNC);
        if (count < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) break;
            return -1;
        }
        if (count != sizeof(cmd)) continue;
        int valid = 1;
        for (int m = 0; m < 4; ++m) valid &= !!isfinite(cmd[m]);
        if (!valid) continue;
        memcpy(out, cmd, sizeof(cmd));
        ++received;
    }
    return received;
}

static int send_frame(int fd, unsigned port, const void *data, size_t bytes) {
    struct sockaddr_in dst = endpoint(port);
    return sendto(fd, data, bytes, MSG_DONTWAIT, (struct sockaddr *)&dst,
                  sizeof(dst)) == (ssize_t)bytes;
}

void io_send_rc_raw(RcPacket *packet) { send_frame(radio, 9004, packet, sizeof(*packet)); }
int io_send_imu(const ImuPacket *packet) { return send_frame(imu, 9003, packet, sizeof(*packet)); }

void io_close(void) {
    if (motor >= 0) close(motor);
    if (imu >= 0) close(imu);
    if (radio >= 0) close(radio);
    motor = imu = radio = -1;
}
