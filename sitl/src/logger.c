// Fault black box. One lock-free producer, one low-priority file writer.
// At a fault seal the entire pre-trigger ring after 50 more samples. The
// solver never waits, forks, copies a large buffer or formats CSV text.
#define _GNU_SOURCE
#include "logger.h"
#include <errno.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

enum { PRE = 5 * 8000, POST = 50, CAPACITY = PRE + POST + 1, REARM = 16000 };
typedef struct { double time; PropulsionState p; } Sample;
typedef struct {
    Sample rows[CAPACITY];
    unsigned head, used, sequence;
    _Atomic int sealed;
} Ring;
static Ring store[2];
static _Atomic int running;
static _Atomic unsigned missed;
static unsigned active, post, cooldown, count, previous;
static pthread_t writer;

static void write_ring(const Ring *ring) {
    char file[90];
    snprintf(file, sizeof(file), "fault_log_%03u.csv", ring->sequence);
    FILE *out = fopen(file, "wx");
    if (!out) {
        fprintf(stderr, "Fault log: %s: %s\n", file, strerror(errno));
        ++missed;
        return;
    }
    fputs("Time", out);
    const char *fields[] = {"DShot", "State", "RPM", "IDC", "BusV", "U", "V", "W",
                            "LoadNm", "ResistedNm"};
    for (unsigned k = 0; k < sizeof(fields)/sizeof(fields[0]); ++k) {
        for (int i = 0; i < 4; ++i) fprintf(out, ",%s%d", fields[k], i);
    }
    fputs(",PackV,FaultMask\n", out);
    unsigned at = (ring->head + CAPACITY - ring->used) % CAPACITY;
    for (unsigned n = 0; n < ring->used; ++n) {
        const Sample *row = &ring->rows[at];
        const PropulsionState *p = &row->p;
        fprintf(out, "%.6f", row->time);
        for (int i = 0; i < 4; ++i) fprintf(out, ",%.6f", p->dshot[i]);
        for (int i = 0; i < 4; ++i) fprintf(out, ",%d", p->state[i]);
        for (int i = 0; i < 4; ++i) fprintf(out, ",%.3f", p->rpm[i]);
        for (int i = 0; i < 4; ++i) fprintf(out, ",%.5f", p->idc[i]);
        for (int i = 0; i < 4; ++i) fprintf(out, ",%.5f", p->bus[i]);
        for (int j = 0; j < 3; ++j) {
            for (int i = 0; i < 4; ++i) fprintf(out, ",%.5f", p->phase[i][j]);
        }
        for (int i = 0; i < 4; ++i) fprintf(out, ",%.7g", p->load[i]);
        for (int i = 0; i < 4; ++i) fprintf(out, ",%.7g", p->resisted[i]);
        fprintf(out, ",%.5f,%u\n", p->v_bus, p->fault_mask);
        at = (at + 1) % CAPACITY;
    }
    int failed = ferror(out);
    if (fclose(out) || failed) {
        fprintf(stderr, "Incomplete fault log: %s\n", file);
        ++missed;
    } else {
        fprintf(stderr, "Fault captured: %s (%u samples)\n", file, ring->used);
    }
}

static void *worker(void *unused) {
    (void)unused;
    int priority = nice(12);
    (void)priority;
    const struct timespec pause = {0, 5000000};
    for (;;) {
        int enabled = atomic_load(&running);
        for (int i = 0; i < 2; ++i) {
            if (atomic_load_explicit(&store[i].sealed, memory_order_acquire)) {
                write_ring(&store[i]);
                atomic_store_explicit(&store[i].sealed, 0, memory_order_release);
            }
        }
        if (!enabled) break;
        nanosleep(&pause, NULL);
    }
    return NULL;
}

int logger_init(void) {
    active = post = cooldown = count = previous = 0;
    atomic_store(&missed, 0);
    memset(store, 0, sizeof(store));
    atomic_store(&running, 1);
    int result = pthread_create(&writer, NULL, worker, NULL);
    if (result) atomic_store(&running, 0);
    return result;
}

static void publish(void) {
    Ring *ring = &store[active];
    if (atomic_load_explicit(&store[1-active].sealed, memory_order_acquire)) {
        ++missed;
        return;
    }
    ring->sequence = ++count;
    atomic_store_explicit(&ring->sealed, 1, memory_order_release);
    active = 1-active;
    store[active].head = store[active].used = 0;
    cooldown = REARM;
}

void logger_record(double time, const PropulsionState *p) {
    Ring *ring = &store[active];
    ring->rows[ring->head] = (Sample){time, *p};
    ring->head = (ring->head+1) % CAPACITY;
    if (ring->used < CAPACITY) ++ring->used;
    const uint32_t rising = p->fault_mask & ~previous;
    previous = p->fault_mask;
    if (cooldown) --cooldown;
    if (post) {
        if (--post == 0) publish();
    } else if (rising && !cooldown) {
        post = POST;
    }
}

unsigned logger_missed(void) { return atomic_load(&missed); }

void logger_stop(void) {
    if (!atomic_load(&running)) return;
    if (post) publish();
    atomic_store(&running, 0);
    pthread_join(writer, NULL);
}
