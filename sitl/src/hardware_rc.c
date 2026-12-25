#define _GNU_SOURCE
#include "hardware_rc.h"
#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/input.h>

static int fd = -1;
static int chan_for_abs[ABS_MAX + 1];
static struct { int min, max; } ranges[ABS_MAX + 1];
static uint16_t cur[16];

void hardware_rc_close(void) {
    if (fd >= 0) { close(fd); fd = -1; }
}

static int scale(int v, int lo, int hi) {
    if (hi == lo) return 1500;
    if (v < lo) v = lo;
    if (v > hi) v = hi;
    long t = ((long)(v - lo) * 1000L) / (hi - lo);
    return (int)(1000 + t);
}

int hardware_rc_init(const char *path) {
    fd = open(path, O_RDONLY | O_NONBLOCK);
    if (fd < 0) {
        fprintf(stderr, "hardware_rc: open(%s): %s\n", path, strerror(errno));
        return -1;
    }

    for (int i = 0; i <= ABS_MAX; i++) chan_for_abs[i] = -1;

    /* EdgeTX "Classic" mapping confirmed by evtest on RadioMaster Pocket */
    chan_for_abs[ABS_X]        = 0;   /* CH1 roll     -> channels[0] */
    chan_for_abs[ABS_Y]        = 1;   /* CH2 pitch    -> channels[1] */
    chan_for_abs[ABS_Z]        = 2;   /* CH3 throttle -> channels[2] */
    chan_for_abs[ABS_RX]       = 3;   /* CH4 yaw      -> channels[3] */
    chan_for_abs[ABS_RY]       = 4;   /* CH5 arm sw   -> channels[4] (AUX1) */
    chan_for_abs[ABS_RZ]       = 5;   /* CH6 mode sw  -> channels[5] (AUX2) */
    chan_for_abs[ABS_THROTTLE] = 5;   /* CH6 mode sw (this radio) */

    /* Sane defaults: sticks centred, throttle low, disarmed, ANGLE on */
    for (int i = 0; i < 16; i++) cur[i] = 1000;
    cur[0] = 1500;
    cur[1] = 1500;
    cur[2] = 1000;
    cur[3] = 1500;
    cur[4] = 1000;
    cur[5] = 1800;

    /* Require working primary axes; never treat a non-radio file as a valid device. */
    int found[6] = {0};
    /* Seed channel state from the device's current axis values */
    for (int code = 0; code <= ABS_MAX; code++) {
        if (chan_for_abs[code] < 0) continue;
        struct input_absinfo info;
        if (ioctl(fd, EVIOCGABS(code), &info) == 0 && info.maximum > info.minimum) {
            found[chan_for_abs[code]] = 1;
            ranges[code].min = info.minimum;
            ranges[code].max = info.maximum;
            int ch = chan_for_abs[code];
            cur[ch] = (uint16_t)scale(info.value, info.minimum, info.maximum);
            fprintf(stderr,
                "hardware_rc: ABS %d range %d..%d init=%d -> ch%d = %u\n",
                code, info.minimum, info.maximum, (int)info.value, ch + 1, cur[ch]);
        } else {
            ranges[code].min = 0;
            ranges[code].max = 2047;
            fprintf(stderr, "hardware_rc: ABS %d ioctl failed, assuming 0..2047\n", code);
        }
    }
    for (int ch = 0; ch < 5; ++ch) {
        if (!found[ch]) {
            fprintf(stderr, "RadioMaster channel %d unavailable\n", ch + 1);
            hardware_rc_close();
            return -1;
        }
    }
    return 0;
}

int hardware_rc_poll(uint16_t channels[16]) {
    if (fd < 0) return 0;
    struct input_event ev;
    ssize_t n;
    while ((n = read(fd, &ev, sizeof(ev))) == (ssize_t)sizeof(ev)) {
        if (ev.type == EV_SYN && ev.code == SYN_DROPPED) return -1;
        if (ev.type == EV_ABS && ev.code <= ABS_MAX) {
            int ch = chan_for_abs[ev.code];
            if (ch >= 0) {
                cur[ch] = (uint16_t)scale(ev.value,
                                          ranges[ev.code].min,
                                          ranges[ev.code].max);
            }
        }
    }
    if (n >= 0 || (errno != EAGAIN && errno != EINTR)) {
        fprintf(stderr, "hardware_rc: radio lost; sending disarm\n");
        return -1;
    }
    memcpy(channels, cur, sizeof(cur));
    return 1;   /* always a valid frame; state persists between calls */
}