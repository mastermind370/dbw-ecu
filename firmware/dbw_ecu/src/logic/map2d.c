#include "map2d.h"

/* Index i such that ax[i] <= v <= ax[i+1]; v is clamped into the axis. */
static uint8_t find(const int16_t *ax, uint8_t n, int16_t *v)
{
    uint8_t i;
    int16_t lo = MAP_RD(&ax[0]);
    int16_t hi = MAP_RD(&ax[n - 1u]);
    if (*v <= lo) { *v = lo; return 0u; }
    if (*v >= hi) { *v = hi; return (uint8_t)(n - 2u); }
    for (i = 0u; i < (uint8_t)(n - 2u); i++) {
        if (*v < MAP_RD(&ax[i + 1u])) { break; }
    }
    return i;
}

static int32_t lerp(int32_t a, int32_t b, int32_t num, int32_t den)
{
    return a + ((b - a) * num) / den;
}

int16_t map2d_lookup(const map2d_t *m, int16_t x, int16_t y)
{
    uint8_t i = find(m->x, m->nx, &x);
    uint8_t j = find(m->y, m->ny, &y);
    int32_t x0 = MAP_RD(&m->x[i]), x1 = MAP_RD(&m->x[i + 1u]);
    int32_t y0 = MAP_RD(&m->y[j]), y1 = MAP_RD(&m->y[j + 1u]);
    const int16_t *r0 = &m->z[(uint16_t)j * m->nx];
    const int16_t *r1 = &m->z[(uint16_t)(j + 1u) * m->nx];
    int32_t za = lerp(MAP_RD(&r0[i]), MAP_RD(&r0[i + 1u]), (int32_t)x - x0, x1 - x0);
    int32_t zb = lerp(MAP_RD(&r1[i]), MAP_RD(&r1[i + 1u]), (int32_t)x - x0, x1 - x0);
    return (int16_t)lerp(za, zb, (int32_t)y - y0, y1 - y0);
}
