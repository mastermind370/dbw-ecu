#include <Arduino.h>
#include <Servo.h>
#include "throttle_servo.h"
#include "../config.h"
#include "../params.h"

static Servo s_servo;
static uint16_t s_us;

void throttle_init(void)
{
    s_servo.attach(PIN_SERVO);
    s_us = SERVO_US_CLOSED;
    s_servo.writeMicroseconds((int)s_us);
}

void throttle_set_pm(uint16_t pm)
{
    uint16_t us;
    if (pm > 1000u) { pm = 1000u; }
    us = (uint16_t)(SERVO_US_CLOSED +
                    ((uint32_t)pm * (uint32_t)(SERVO_US_WOT - SERVO_US_CLOSED)) / 1000UL);
    if (us != s_us) {
        s_us = us;
        s_servo.writeMicroseconds((int)us);
    }
}

uint16_t throttle_get_us(void)
{
    return s_us;
}
