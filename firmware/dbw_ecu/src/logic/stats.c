#include "stats.h"

void stat16_reset(stat16_t *s)
{
    s->min = 0xFFFFu;
    s->max = 0u;
    s->sum = 0u;
    s->n = 0u;
}

void stat16_add(stat16_t *s, uint16_t v)
{
    if (v < s->min) { s->min = v; }
    if (v > s->max) { s->max = v; }
    s->sum += v;
    s->n++;
    /* Keep the running average valid for very long runs: halve both. */
    if (s->sum >= 0x80000000UL || s->n >= 0x80000000UL) {
        s->sum >>= 1;
        s->n >>= 1;
    }
}

uint16_t stat16_avg(const stat16_t *s)
{
    if (s->n == 0u) { return 0u; }
    return sat_u16((s->sum + (s->n >> 1)) / s->n);
}

uint16_t stat16_min(const stat16_t *s)
{
    return (s->n == 0u) ? 0u : s->min;
}

uint16_t sat_u16(uint32_t v)
{
    return (v > 0xFFFFUL) ? (uint16_t)0xFFFFu : (uint16_t)v;
}
