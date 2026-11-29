/* rom.h - read-only tables in flash on the AVR (PROGMEM), plain memory on the host.
 * On the AVR, ordinary `const` data is copied to RAM at boot; ROM tables are not. */
#ifndef DBW_ROM_H
#define DBW_ROM_H
#include <stdint.h>
#if defined(__AVR__)
#include <avr/pgmspace.h>
#define ROM PROGMEM
#define ROM_RD16(p) ((uint16_t)pgm_read_word(p))
#define ROM_RD8(p)  ((uint8_t)pgm_read_byte(p))
#else
#define ROM
#define ROM_RD16(p) (*(p))
#define ROM_RD8(p)  (*(p))
#endif
#endif
