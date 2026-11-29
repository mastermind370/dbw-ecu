#include <Arduino.h>
#include <LiquidCrystal.h>
#include <string.h>
#include "lcd_display.h"
#include "../config.h"

static LiquidCrystal s_lcd(PIN_LCD_RS, PIN_LCD_E, PIN_LCD_D4, PIN_LCD_D5, PIN_LCD_D6, PIN_LCD_D7);
static char s_fb[32];      /* desired content */
static char s_shadow[32];  /* what the LCD currently shows */
static uint8_t s_hw_pos;   /* LCD address counter position, 0xFF = unknown */
static uint8_t s_scan;     /* round-robin scan start */

void lcd_init(void)
{
    s_lcd.begin(16, 2);
    s_lcd.clear();                 /* DDRAM = spaces, cursor home */
    memset(s_fb, ' ', sizeof s_fb);
    memset(s_shadow, ' ', sizeof s_shadow);
    s_hw_pos = 0u;
    s_scan = 0u;
}

void lcd_set_line(uint8_t row, const char *text)
{
    uint8_t i;
    char *dst;
    if (row > 1u) { return; }
    dst = &s_fb[row * 16u];
    for (i = 0u; i < 16u; i++) {
        if (*text != '\0') {
            dst[i] = *text++;
        } else {
            dst[i] = ' ';
        }
    }
}

uint8_t lcd_flush(uint8_t max_writes)
{
    uint8_t writes = 0u;
    uint8_t scanned;
    for (scanned = 0u; scanned < 32u && writes < max_writes; scanned++) {
        uint8_t i = s_scan;
        if (s_fb[i] != s_shadow[i]) {
            if (s_hw_pos != i) {
                if ((uint8_t)(writes + 1u) >= max_writes) {
                    break;  /* no room for cursor move + char this tick */
                }
                s_lcd.setCursor(i & 15u, i >> 4);
                writes++;
            }
            s_lcd.write((uint8_t)s_fb[i]);
            s_shadow[i] = s_fb[i];
            writes++;
            /* Address counter auto-increments, but not from col 15 to row 1. */
            s_hw_pos = ((i & 15u) == 15u) ? 0xFFu : (uint8_t)(i + 1u);
        }
        s_scan = (uint8_t)((s_scan + 1u) & 31u);
    }
    return writes;
}
