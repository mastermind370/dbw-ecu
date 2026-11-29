#pragma once
#include <stdint.h>
class Servo { public: uint8_t attach(int); void writeMicroseconds(int); };
