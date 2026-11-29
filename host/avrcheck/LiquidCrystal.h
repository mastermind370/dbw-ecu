#pragma once
#include <stdint.h>
#include <stddef.h>
class LiquidCrystal {
public:
    LiquidCrystal(uint8_t, uint8_t, uint8_t, uint8_t, uint8_t, uint8_t);
    void begin(uint8_t, uint8_t);
    void clear(void);
    void setCursor(uint8_t, uint8_t);
    size_t write(uint8_t);
};
