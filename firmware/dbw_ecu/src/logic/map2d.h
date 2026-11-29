/* map2d.h - 2-D lookup table with bilinear interpolation (pure logic).
 * Tables live in flash on the AVR (PROGMEM) to save RAM; MAP_ROM/MAP_RD
 * hide that so the same code runs on the host. Axes must be strictly
 * increasing. Inputs outside the axes are clamped. */
#ifndef DBW_MAP2D_H
#define DBW_MAP2D_H

#include <stdint.h>

#include "rom.h"
#define MAP_ROM ROM
#define MAP_RD(p) ((int16_t)ROM_RD16((const uint16_t *)(p)))

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    const int16_t *x;  /* nx, columns */
    const int16_t *y;  /* ny, rows */
    const int16_t *z;  /* ny * nx, row-major: z[j * nx + i] */
    uint8_t nx;
    uint8_t ny;
} map2d_t;

int16_t map2d_lookup(const map2d_t *m, int16_t x, int16_t y);

#ifdef __cplusplus
}
#endif
#endif
