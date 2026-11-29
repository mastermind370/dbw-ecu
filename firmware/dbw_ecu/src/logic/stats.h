/* stats.h - tiny min/max/avg accumulator (pure logic, host-testable). */
#ifndef DBW_STATS_H
#define DBW_STATS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint16_t min;
    uint16_t max;
    uint32_t sum;
    uint32_t n;
} stat16_t;

void     stat16_reset(stat16_t *s);
void     stat16_add(stat16_t *s, uint16_t v);
uint16_t stat16_avg(const stat16_t *s);  /* rounded, 0 if empty */
uint16_t stat16_min(const stat16_t *s);  /* 0 if empty */
uint16_t sat_u16(uint32_t v);            /* saturate to 0..65535 */

#ifdef __cplusplus
}
#endif
#endif
