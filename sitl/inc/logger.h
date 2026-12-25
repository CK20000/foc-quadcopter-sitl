#pragma once
#include "propulsion.h"
#ifdef __cplusplus
extern "C" {
#endif
int logger_init(void);
void logger_record(double sim_time, const PropulsionState *prop);
void logger_stop(void);
unsigned logger_missed(void);
#ifdef __cplusplus
}
#endif
