/* mon.h - fault qualification ("debouncing") of diagnostic monitors,
 * modelled on the AUTOSAR DEM counter-based debounce algorithm.
 * Every sample moves a counter: failed -> +inc (up to fail_thr), passed ->
 * -dec (down to pass_thr). Reaching fail_thr qualifies FAILED, reaching
 * pass_thr qualifies PASSED. With `jump`, a failed sample first jumps a
 * negative counter to 0 (and vice versa), which turns the counter into a
 * "N consecutive samples" timer. Parameters are passed per call so that the
 * per-monitor RAM is only 3 bytes. */
#ifndef DBW_MON_H
#define DBW_MON_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { MON_UNKNOWN = 0, MON_PASSED = 1, MON_FAILED = 2 } mon_state_t;
typedef enum { MON_EV_NONE = 0, MON_EV_FAILED = 1, MON_EV_PASSED = 2 } mon_event_t;

typedef struct {
    int16_t ctr;
    uint8_t state;
} mon_t;

void        mon_reset(mon_t *m);
mon_event_t mon_report(mon_t *m, bool failed, int16_t inc, int16_t dec,
                       int16_t fail_thr, int16_t pass_thr, bool jump);

#ifdef __cplusplus
}
#endif
#endif
