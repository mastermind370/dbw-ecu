#include <Arduino.h>
#include "ramstat.h"

#if defined(__AVR__)
/* Linker symbol: first byte after .data/.bss (start of the unused heap).
 * This firmware never calls malloc, so everything above it is stack space. */
extern uint8_t __heap_start;
static uint8_t *s_lo;
static uint8_t *s_hi;

__attribute__((noinline)) void ram_paint(void)
{
    uint8_t marker;
    uint8_t *p = &__heap_start;
    uint8_t *sp = &marker;
    s_lo = p;
    s_hi = sp - 32;  /* keep clear of the current frame */
    while (p < s_hi) {
        *p++ = 0xA5u;
    }
}

uint16_t ram_free_min(void)
{
    uint8_t *p = s_lo;
    uint16_t n = 0u;
    while (p < s_hi && *p == 0xA5u) {
        p++;
        n++;
    }
    return n;
}
#else
void ram_paint(void) {}
uint16_t ram_free_min(void) { return 0u; }
#endif
