// Test actual evdev channel mapping, startup interlock and disconnect handling
// without requiring a radio. Fake only the Linux input fd and UDP sink.
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <linux/input.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include "rc_thread.h"

static _Atomic int stage;
static int sent = 0;
static int mode_abs;
static _Atomic unsigned frames = 0;

static int mock_open(const char *path, int flags) {
    if (!strcmp(path, "/dev/fake") && (flags & O_NONBLOCK)) return 100;
    return -1;
}
static int mock_close(int fd) { return fd == 100 ? 0 : -1; }
static int mock_ioctl(int fd, unsigned long code, struct input_absinfo *info) {
    unsigned axis = _IOC_NR(code)-_IOC_NR(EVIOCGABS(0));
    if (fd != 100 || (axis > ABS_RY && axis != (unsigned)mode_abs)) return -1;
    *info = (struct input_absinfo){.minimum=0, .maximum=2047, .value=1024};
    if (axis == ABS_RY) info->value = 2047;
    return 0;
}
static ssize_t mock_read(int fd, struct input_event *ev, size_t n) {
    (void)fd;
    (void)n;
    int step = atomic_load(&stage);
    static const int first[] = {2047, 0, 0, 1024, 0};
    static const int second[] = {0, 2047, 1024, 0, 2047};
    if (step == 3) {
        errno = ENODEV;
        return -1;
    }
    if (!step || sent >= step * 6) {
        errno = EAGAIN;
        return -1;
    }
    int pos = sent++ % 6;
    ev->type = EV_ABS;
    ev->code = pos == 5 ? mode_abs : pos;
    ev->value = pos == 5 ? 2047 : (step == 1 ? first[pos] : second[pos]);
    return sizeof(*ev);
}

#define open mock_open
#define ioctl mock_ioctl
#define read mock_read
#define close mock_close
#include "../sitl/src/hardware_rc.c"
#undef open
#undef ioctl
#undef read
#undef close

void io_send_rc_raw(RcPacket *packet) {
    (void)packet;
    ++frames;
}
static void expect(int step, const unsigned channels[6]) {
    for (int i = 0; i < 6; ++i) {
        if (rc_channel(i) != channels[i]) {
            fprintf(stderr, "stage %d channel %d got %u wanted %u\n", step, i,
                    rc_channel(i), channels[i]);
            exit(2);
        }
    }
}

int main(void) {
    setenv("RC_SOURCE", "pocket", 1);
    setenv("RC_DEVICE", "/dev/fake", 1);
    const unsigned expected[4][6] = {
        {1500, 1500, 1000, 1500, 1000, 1800},
        {2000, 1000, 1000, 1500, 1000, 2000},
        {1000, 2000, 1500, 1000, 2000, 2000},
        {1500, 1500, 1000, 1500, 1000, 1800}
    };
    for (mode_abs = ABS_RZ; mode_abs <= ABS_THROTTLE; ++mode_abs) {
        sent = 0;
        stage = frames = 0;
        if (rc_thread_start()) return 1;
        for (int i = 0; i < 4; ++i) {
            unsigned before = atomic_load(&frames);
            atomic_store(&stage, i);
            for (unsigned tries = 0; tries < 250 && frames < before+4; ++tries) {
                rc_set_tick(tries + 1);
                usleep(1000);
            }
            if (atomic_load(&frames) < before+4) return 3;
            expect(i, expected[i]);
        }
        if (rc_connected()) return 4;
        rc_thread_stop();
    }
    puts("PASS evdev AETR/AUX, both CH6 mappings, arm-low interlock and disconnect (mock fd)");
    return 0;
}
