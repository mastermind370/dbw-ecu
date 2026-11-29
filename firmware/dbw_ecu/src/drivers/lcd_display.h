/* lcd_display.h - LCD1602 with a frame buffer and bounded-time refresh.
 *
 * Each HD44780 write costs ~0.1 ms with the LiquidCrystal library, so a full
 * redraw (32 chars + cursor moves) would take >3 ms. Instead, the app writes
 * text into a frame buffer and lcd_flush() sends at most N changed
 * characters/commands per tick, keeping worst-case task time bounded. */
#ifndef DBW_LCD_DISPLAY_H
#define DBW_LCD_DISPLAY_H

#include <stdint.h>

void    lcd_init(void);                              /* blocking, setup only */
void    lcd_set_line(uint8_t row, const char *text); /* pads/truncates to 16 */
uint8_t lcd_flush(uint8_t max_writes);               /* returns writes done */

#endif
