// Host mock of LiquidCrystal: emulates the HD44780 address counter so the
// simulator can show exactly what the real LCD would display.
#ifndef HOST_SIM_LIQUIDCRYSTAL_H
#define HOST_SIM_LIQUIDCRYSTAL_H

#include <stdint.h>
#include <stddef.h>

class LiquidCrystal {
public:
    LiquidCrystal(uint8_t rs, uint8_t en, uint8_t d4, uint8_t d5, uint8_t d6, uint8_t d7);
    void begin(uint8_t cols, uint8_t rows);
    void clear(void);
    void setCursor(uint8_t col, uint8_t row);
    size_t write(uint8_t c);
};

// Simulator access: 2 rows x 16 chars, NUL-terminated rows; and write count.
void sim_lcd_get(char row0[17], char row1[17]);
unsigned long sim_lcd_ops(void);

#endif
