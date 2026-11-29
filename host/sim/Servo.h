#ifndef HOST_SIM_SERVO_H
#define HOST_SIM_SERVO_H

#include <stdint.h>

class Servo {
public:
    uint8_t attach(int pin);
    void writeMicroseconds(int us);
};

int sim_servo_us(void);

#endif
