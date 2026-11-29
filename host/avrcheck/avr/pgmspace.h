#pragma once
#include <stdint.h>
#define PROGMEM __attribute__((section(".progmem.data")))
#define pgm_read_word(addr) (*(const uint16_t *)(addr))
