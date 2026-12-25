#include "foc_dshot.h"
#ifdef HOST_BUILD
#include "virtual_stm32.h"
#else
#include "stm32g4xx.h"
#endif

DShotState dshot = {0};

/* ============================================================
 * Timing — TIM2 free-runs at the 170 MHz kernel clock (APB1 = /1)
 * All timeouts are in raw ticks: unsigned subtraction is wrap-safe
 * over the full 2^32 range (25.3 s). Do NOT convert to us first,
 * CNT/170 wraps at 25.26e6, not 2^32, and breaks (now - last).
 * ============================================================ */
#define F_CPU_HZ              170000000UL
#define TICKS_PER_US          (F_CPU_HZ / 1000000UL)

#define DSHOT_BITRATE_HZ      300000UL                     /* DShot300 */
#define NOMINAL_PERIOD_TICKS  (F_CPU_HZ / DSHOT_BITRATE_HZ) /* ~566 */
#define PERIOD_MIN_TICKS      (NOMINAL_PERIOD_TICKS * 3UL / 4UL)
#define PERIOD_MAX_TICKS      (NOMINAL_PERIOD_TICKS * 5UL / 4UL)

#define FRAME_GAP_TICKS       (10UL * TICKS_PER_US)        /* idle > 10 us = new frame */
#define FAILSAFE_TICKS        (100000UL * TICKS_PER_US)    /* 100 ms no valid frame */
#define ARM_TICKS             (100000UL * TICKS_PER_US)    /* 100 ms of zero throttle */

/* ============================================================
 * Init — PA0 EXTI on both edges + TIM2 free-running timestamp
 * ============================================================ */
void dshot_init(void) {
    /* 1. PA0 = input, pull-up */
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN;
    GPIOA->MODER  = (GPIOA->MODER  & ~GPIO_MODER_MODE0)
                  |  (0UL << GPIO_MODER_MODE0_Pos);
    GPIOA->PUPDR  = (GPIOA->PUPDR  & ~GPIO_PUPDR_PUPD0)
                  |  (1UL << GPIO_PUPDR_PUPD0_Pos);

    /* 2. SYSCFG: EXTI line 0 -> PA0 */
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    SYSCFG->EXTICR[0] = (SYSCFG->EXTICR[0] & ~SYSCFG_EXTICR1_EXTI0)
                      |  (0UL << SYSCFG_EXTICR1_EXTI0_Pos);

    /* 3. TIM2: free-running 32-bit @ 170 MHz (timestamp source) */
    RCC->APB1ENR1 |= RCC_APB1ENR1_TIM2EN;
    TIM2->CR1   = 0;
    TIM2->PSC   = 0;
    TIM2->ARR   = 0xFFFFFFFFUL;
    TIM2->EGR   = TIM_EGR_UG;
    TIM2->CR1   = TIM_CR1_CEN;

    /* 4. State (before the interrupt can fire) */
    dshot._state             = DSHOT_STATE_RX;
    dshot._rx_count          = 0;
    dshot._frame_ready       = false;
    dshot._last_edge         = TIM2->CNT;
    dshot._last_frame_ticks  = 0;
    dshot._zero_since_ticks  = 0;
    dshot._have_frame        = false;
    dshot._zero_timing       = false;
    dshot.throttle           = 0.0f;
    dshot.armed              = false;
    dshot.bidir              = (DSHOT_BIDIR != 0);
    dshot.frames_ok          = 0;
    dshot.frames_bad         = 0;
    dshot.command            = 0;
    dshot.edges              = 0;
    dshot.last_frame         = 0;
    dshot.period_ticks       = 0;
    dshot.erpm_setpoint      = 0;

    /* 5. EXTI0: both edges, interrupt enabled, clear pending */
    EXTI->RTSR1 |= EXTI_RTSR1_RT0;
    EXTI->FTSR1 |= EXTI_FTSR1_FT0;
    EXTI->PR1    = EXTI_PR1_PIF0;
    EXTI->IMR1  |= EXTI_IMR1_IM0;

    /* 6. NVIC — the edge ISR must never wait behind SysTick or anything else.
     *    (On the Arduino test, SysTick delayed every 2nd frame's first edge by
     *    ~140 cycles and corrupted the first bit.) */
#ifndef HOST_BUILD
    NVIC_SetPriority(SysTick_IRQn, 15);
#endif
    NVIC_SetPriority(EXTI0_IRQn, 0);
    NVIC_EnableIRQ(EXTI0_IRQn);
}

/* ============================================================
 * EXTI0 ISR — fires on every edge of PA0 (both polarities)
 * ============================================================ */
void EXTI0_IRQHandler(void) {
    uint32_t now = TIM2->CNT;              /* timestamp first, nothing before it */
    EXTI->PR1 = EXTI_PR1_PIF0;             /* clear pending */
    dshot.edges++;

    /* Idle gap -> a new frame starts: realign, drop any unconsumed frame */
    if ((now - dshot._last_edge) > FRAME_GAP_TICKS) {
        dshot._rx_count    = 0;
        dshot._frame_ready = false;
    }
    dshot._last_edge = now;

    uint16_t n = dshot._rx_count;
    if (n < 32) {
        dshot._rx_buf[n] = now;
        dshot._rx_count  = ++n;
        if (n == 32) dshot._frame_ready = true;
    }
}

/* ============================================================
 * Decode 32 edge timestamps -> 16-bit DShot frame.
 * Polarity-agnostic: measures the width of pulse i (edge 2i -> 2i+1),
 * so it works for normal and inverted (bidirectional) signalling.
 * The 0/1 threshold is derived from the measured bit period, so it
 * tracks the real clock / bit rate instead of a hard-coded number.
 * ============================================================ */
static bool _decode_frame(const uint32_t *ts, uint16_t *out) {
    /* Average bit period from edge 0 to edge 30 (15 full bit periods) */
    uint32_t period = (ts[30] - ts[0]) / 15UL;
    dshot.period_ticks = period;
    if (period < PERIOD_MIN_TICKS || period > PERIOD_MAX_TICKS) return false;

    /* 0 bit = 37.5 % high, 1 bit = 75 % high -> midpoint 56.25 % = 9/16 */
    uint32_t thr = (period * 9UL) >> 4;

    uint16_t frame = 0;
    for (int i = 0; i < 16; i++) {
        uint32_t high = ts[2*i + 1] - ts[2*i];
        dshot.high_ticks[i] = high;
        frame = (uint16_t)((frame << 1) | (high > thr ? 1u : 0u));
    }

    /* [15:5]=throttle, [4]=telemetry request, [3:0]=CRC over the top 12 bits */
    uint16_t tt       = frame >> 4;
    uint16_t crc_rx   = frame & 0x0F;
    uint16_t crc_calc = (tt ^ (tt >> 4) ^ (tt >> 8)) & 0x0F;
#if DSHOT_BIDIR
    crc_calc = (~crc_calc) & 0x0F;          /* bidirectional DShot: inverted CRC */
#endif
    if (crc_calc != crc_rx) return false;

    *out = frame;
    return true;
}

/* ============================================================
 * Called every FOC cycle. Decodes when a frame is complete.
 * ============================================================ */
void dshot_poll(void) {
    uint32_t now = TIM2->CNT;

    if (dshot._frame_ready) {
        uint32_t ts[32];

        /* Snapshot under IRQ-off so the ISR can't overwrite mid-copy */
        NVIC_DisableIRQ(EXTI0_IRQn);
        for (int i = 0; i < 32; i++) ts[i] = dshot._rx_buf[i];
        dshot._frame_ready = false;
        dshot._rx_count    = 0;
        NVIC_EnableIRQ(EXTI0_IRQn);

        uint16_t frame;
        if (_decode_frame(ts, &frame)) {
            uint16_t v = (frame >> 4) >> 1;          /* 11-bit value, 0..2047 */
            if (v >= 48) {
                dshot.throttle = (float)(v - 48u) * (1.0f / 1999.0f);
                dshot.command  = 0;
            } else {                                  /* 0 = disarm, 1..47 = commands */
                dshot.throttle = 0.0f;
                dshot.command  = v;
            }
            dshot.last_frame = frame;
            dshot.frames_ok++;
            dshot._last_frame_ticks = now;
            dshot._have_frame       = true;
        } else {
            dshot.frames_bad++;
        }
    }

    /* Failsafe: no valid frame for 100 ms -> throttle 0 AND disarm */
    if (dshot._have_frame && (now - dshot._last_frame_ticks) > FAILSAFE_TICKS) {
        dshot.throttle    = 0.0f;
        dshot.armed       = false;
        dshot._have_frame = false;
    }

    /* Arm latch: valid frames present AND 100 ms at zero throttle */
    if (dshot._have_frame && dshot.throttle < 0.02f) {
        if (!dshot._zero_timing) {
            dshot._zero_timing      = true;
            dshot._zero_since_ticks = now;
        } else if ((now - dshot._zero_since_ticks) > ARM_TICKS) {
            dshot.armed = true;
        }
    } else {
        dshot._zero_timing = false;
    }
}

void dshot_set_erpm(uint32_t erpm) {
    dshot.erpm_setpoint = erpm;   /* v2 will transmit this */
}