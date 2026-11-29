/* debounce.h - counter debounce for digital inputs (pure logic). */
#ifndef DBW_DEBOUNCE_H
#define DBW_DEBOUNCE_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool    stable;   /* debounced state */
    bool    changed;  /* true for exactly one update after a state change */
    uint8_t count;
    uint8_t n;        /* consecutive differing samples needed */
} debounce_t;

void debounce_init(debounce_t *d, uint8_t n, bool initial);
bool debounce_update(debounce_t *d, bool raw);

#ifdef __cplusplus
}
#endif
#endif
