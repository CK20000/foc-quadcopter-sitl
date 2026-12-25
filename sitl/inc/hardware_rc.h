#ifndef HARDWARE_RC_H
#define HARDWARE_RC_H

#include <stdint.h>

int  hardware_rc_init(const char *evdev_path);   /* 0 = ok, -1 = fail */
int  hardware_rc_poll(uint16_t channels[16]);    /* 1 = updated, 0 = idle */
void hardware_rc_close(void);

#endif