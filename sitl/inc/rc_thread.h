#pragma once
#include "io.h"
#ifdef __cplusplus
extern "C" {
#endif
int rc_thread_start(void);
void rc_set_tick(uint64_t tick);
void rc_thread_stop(void);
unsigned rc_max_gap_us(void);
int rc_connected(void);
unsigned rc_channel(unsigned channel);
#ifdef __cplusplus
}
#endif
