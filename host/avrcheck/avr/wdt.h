#pragma once
#include <stdint.h>
/* declaration-only stand-ins for avr-libc (compile check, never linked) */
#define WDTO_15MS 0
#define WDTO_60MS 2
void wdt_enable(uint8_t v);
void wdt_disable(void);
void wdt_reset(void);
