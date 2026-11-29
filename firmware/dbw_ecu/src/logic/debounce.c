#include "debounce.h"

void debounce_init(debounce_t *d, uint8_t n, bool initial)
{
    d->stable = initial;
    d->changed = false;
    d->count = 0u;
    d->n = (n == 0u) ? 1u : n;
}

bool debounce_update(debounce_t *d, bool raw)
{
    d->changed = false;
    if (raw != d->stable) {
        d->count++;
        if (d->count >= d->n) {
            d->stable = raw;
            d->changed = true;
            d->count = 0u;
        }
    } else {
        d->count = 0u;
    }
    return d->stable;
}
