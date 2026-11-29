/* throttle_servo.h - SG90 throttle-plate actuator. */
#ifndef DBW_THROTTLE_SERVO_H
#define DBW_THROTTLE_SERVO_H

#include <stdint.h>

void     throttle_init(void);              /* attaches and commands closed */
void     throttle_set_pm(uint16_t pm);     /* 0 = closed, 1000 = WOT */
uint16_t throttle_get_us(void);

#endif
