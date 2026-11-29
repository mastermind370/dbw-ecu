/* io.h - digital/analog I/O driver: ADC, buttons, MIL, buzzer, heartbeat. */
#ifndef DBW_IO_H
#define DBW_IO_H

#include <stdint.h>

void     io_init(void);
uint16_t io_adc_read(uint8_t pin);
bool     io_button_pressed(uint8_t pin);  /* true = pressed (pin LOW) */
void     io_mil_set(bool on);
void     io_buzzer_set(bool on);
void     io_heartbeat_toggle(void);

#endif
