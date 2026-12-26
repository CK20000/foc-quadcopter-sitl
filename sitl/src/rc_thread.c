// Dedicated 250 Hz ELRS-period sender; no wait or console output on the solver.
#define _GNU_SOURCE
#include "rc_thread.h"
#include "hardware_rc.h"
#include "course_script.h"
#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define RC_PERIOD_NS 4000000ULL
static pthread_t thread;
static _Atomic int running, connected;
static _Atomic uint64_t tick;
static _Atomic unsigned max_gap, channel[6];
static enum { HOLD, SCRIPT, POCKET } source;
static enum { SHORT, LONG, COURSE } script;

void rc_set_tick(uint64_t step) { atomic_store(&tick, step); }
unsigned rc_max_gap_us(void) { return atomic_load(&max_gap); }
int rc_connected(void) { return atomic_load(&connected); }
unsigned rc_channel(unsigned index) { return index < 6 ? atomic_load(&channel[index]) : 0; }

static void safe(RcPacket *rc) {
    for (int k = 0; k < 16; ++k) rc->channels[k] = 1000;
    rc->channels[0] = rc->channels[1] = rc->channels[3] = 1500;
    rc->channels[5] = 1800;
}

// Explicit SITL-only stick sequence. It arms once, never auto-rearms, never
// writes motor commands and never reads back attitude or modifies physics.
static void profile(RcPacket *rc, double seconds) {
    safe(rc);
    if (seconds < 7.0 || seconds >= 16.0) return;
    rc->channels[4] = 1800;
    if (seconds < 9.0) return;
    if (seconds < 9.48) rc->channels[2] = 1575;
    else if (seconds < 9.86) rc->channels[2] = 1400;
    else if (seconds < 14.0) rc->channels[2] = 1484;
    else if (seconds < 15.4) rc->channels[2] = 1410;
}

// Open-loop stick table for the obstacle course. Time is the only input: no
// position or height is read back.
static void course_profile(RcPacket *rc, double seconds) {
    safe(rc);
    const double k = (seconds - COURSE_START) / COURSE_STEP;
    if (seconds < 7.0 || k >= COURSE_ROWS - 1) return;
    rc->channels[4] = 1800;
    if (k < 0) return;
    const int row = (int)k;
    for (int c = 0; c < 4; ++c) {
        const double a = course_sticks[row][c], b = course_sticks[row + 1][c];
        rc->channels[c] = (uint16_t)(a + (b - a) * (k - row) + 0.5);
    }
}

// Longer open-loop demo flight: climb, hover, slow descent, disarm on the pad.
// Hover height drifts from run to run because there is no altitude hold.
static void long_profile(RcPacket *rc, double seconds) {
    safe(rc);
    if (seconds < 7.0 || seconds >= 41.0) return;
    rc->channels[4] = 1800;
    if (seconds < 9.0) return;
    if (seconds < 9.48) rc->channels[2] = 1575;
    else if (seconds < 11.5) rc->channels[2] = 1488;
    else if (seconds < 11.8) rc->channels[2] = 1400;
    else if (seconds < 30.0) rc->channels[2] = 1484;
    else if (seconds < 30.3) rc->channels[2] = 1440;
    else if (seconds < 40.0) rc->channels[2] = 1480;
}

static uint64_t monotonic_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + ts.tv_nsec;
}

static void *sender(void *arg) {
    (void)arg;
    const char *cpu = getenv("FOC_RC_CPU");
    if (cpu && atoi(cpu) >= 0 && atoi(cpu) < CPU_SETSIZE) {
        cpu_set_t mask;
        CPU_ZERO(&mask);
        CPU_SET(atoi(cpu), &mask);
        pthread_setaffinity_np(pthread_self(), sizeof(mask), &mask);
    }
    struct sched_param sp = {.sched_priority = 20};
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp)) {
        fprintf(stderr, "RC: normal scheduling (SCHED_FIFO unavailable)\n");
    }
    RcPacket rc;
    safe(&rc);
    int arm_ready = 0;
    uint64_t now = monotonic_ns(), next = now, previous = now;
    uint64_t last_progress = now, last_tick = 0;
    while (atomic_load(&running)) {
        const struct timespec deadline = {(time_t)(next/1000000000), (long)(next%1000000000)};
        while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &deadline, NULL) == EINTR) {}
        now = monotonic_ns();
        next += RC_PERIOD_NS;
        if (next <= now) next = now + RC_PERIOD_NS;
        unsigned gap = (unsigned)((now - previous) / 1000);
        if (gap > atomic_load(&max_gap)) atomic_store(&max_gap, gap);
        previous = now;
        uint64_t t = atomic_load(&tick);
        if (last_tick != t) {
            last_progress = now;
            last_tick = t;
        }
        rc.timestamp = (double)t / 8000.0;
        if (source == POCKET && atomic_load(&connected)) {
            if (hardware_rc_poll(rc.channels) != 1) {
                atomic_store(&connected, 0);
                hardware_rc_close();
            } else if (rc.channels[4] <= 1200 && rc.channels[2] <= 1050) {
                arm_ready = 1;
            }
            if (!arm_ready || !atomic_load(&connected)) safe(&rc);
        } else if (source == SCRIPT) {
            if (script == COURSE) course_profile(&rc, rc.timestamp);
            else if (script == LONG) long_profile(&rc, rc.timestamp);
            else profile(&rc, rc.timestamp);
        } else {
            safe(&rc);
        }
        if (now - last_progress > 100000000ULL) {
            arm_ready = 0;
            safe(&rc);
        }
        for (int k = 0; k < 6; ++k) atomic_store(&channel[k], rc.channels[k]);
        io_send_rc_raw(&rc);
    }
    safe(&rc);
    io_send_rc_raw(&rc);
    return NULL;
}

int rc_thread_start(void) {
    const char *src = getenv("RC_SOURCE");
    const char *device = getenv("RC_DEVICE");
    if (src && !strcmp(src, "pocket")) {
        source = POCKET;
        if (hardware_rc_init(device ? device : "/dev/input/event0")) return -1;
    } else if (src && !strcmp(src, "script")) {
        source = SCRIPT;
        const char *flight = getenv("FOC_SCRIPT");
        script = !flight ? SHORT : !strcmp(flight, "course") ? COURSE :
                 !strcmp(flight, "long") ? LONG : SHORT;
    } else if (!src || !strcmp(src, "hold")) {
        source = HOLD;
    } else return -1;
    atomic_store(&tick, 0);
    atomic_store(&connected, 1);
    atomic_store(&running, 1);
    atomic_store(&max_gap, 0);
    int error = pthread_create(&thread, NULL, sender, NULL);
    if (error) {
        atomic_store(&running, 0);
        hardware_rc_close();
    }
    return error;
}

void rc_thread_stop(void) {
    if (!atomic_exchange(&running, 0)) return;
    pthread_join(thread, NULL);
    hardware_rc_close();
}
