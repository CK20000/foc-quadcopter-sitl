#ifndef FOC_DSHOT_H
#define FOC_DSHOT_H

#include <stdint.h>
#include <stdbool.h>

/* Must match Betaflight: dshot_bidir = ON -> 1 (inverted CRC), OFF -> 0 */
#ifndef DSHOT_BIDIR
#define DSHOT_BIDIR 0
#endif

typedef enum {
    DSHOT_STATE_IDLE = 0,
    DSHOT_STATE_RX,
    DSHOT_STATE_GAP,
    DSHOT_STATE_ERROR,
} DShotPhase;

typedef struct {
    /* --- Public (read from FOC core) --- */
    volatile float    throttle;       /* 0.0 .. 1.0 */
    volatile bool     armed;          /* valid frames seen AND 100 ms at zero throttle */
    volatile bool     bidir;          /* compile-time DSHOT_BIDIR */
    volatile uint32_t frames_ok;
    volatile uint32_t frames_bad;
    volatile uint16_t command;        /* DShot special command 1..47, 0 = none */

    /* Set by FOC core before next TX (v1: unused) */
    volatile uint32_t erpm_setpoint;

    /* --- Debug (read-only, used by the test loop in main.c) --- */
    volatile uint32_t edges;          /* total edges seen by the ISR */
    volatile uint16_t last_frame;     /* last CRC-valid raw 16-bit frame */
    volatile uint32_t period_ticks;   /* measured bit period of last frame */
    uint32_t          high_ticks[16]; /* pulse widths of last decoded frame */

    /* --- Internal --- */
    DShotPhase        _state;
    uint32_t          _rx_buf[32];
    volatile uint16_t _rx_count;
    volatile bool     _frame_ready;
    volatile uint32_t _last_edge;     /* TIM2 ticks of previous edge */
    uint32_t          _last_frame_ticks;
    uint32_t          _zero_since_ticks;
    bool              _have_frame;
    bool              _zero_timing;
} DShotState;

extern DShotState dshot;

void dshot_init(void);
void dshot_poll(void);                       /* call every FOC cycle */
void dshot_set_erpm(uint32_t erpm);          /* v1: stored only, v2: transmitted */

/* EXTI0_IRQHandler is defined in foc_dshot.c and declared by startup vector */

#endif /* FOC_DSHOT_H */