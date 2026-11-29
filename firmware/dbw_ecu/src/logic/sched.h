/* sched.h - fixed-tick cooperative scheduler (pure logic, host-testable).
 *
 * - One base tick (e.g. 10 ms). Each task runs every period_ticks ticks,
 *   phase-shifted by offset_ticks, in table order.
 * - The time source is injected (micros() on the UNO, a fake clock in tests).
 * - Measured per tick: release lateness (start - ideal release), period
 *   between consecutive tick starts, busy time (all tasks of the tick).
 * - Measured per task: execution time, budget violations.
 * - Overrun handling: a tick whose busy time exceeds the base period is an
 *   overrun. If one or more whole release points were missed, they are
 *   counted in `missed` and dropped (not replayed), so the schedule
 *   re-synchronises instead of bursting.
 */
#ifndef DBW_SCHED_H
#define DBW_SCHED_H

#include <stdint.h>
#include <stdbool.h>
#include "stats.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef uint32_t (*sched_clock_fn)(void);
typedef void (*sched_task_fn)(void);

typedef struct {
    /* configuration (static table) */
    const char   *name;
    sched_task_fn fn;
    uint16_t      period_ticks;  /* >= 1 */
    uint16_t      offset_ticks;  /* < period_ticks */
    uint16_t      budget_us;     /* 0 = no budget check */
    /* runtime (zero-initialised) */
    uint16_t      countdown;
    uint16_t      budget_viol;
    stat16_t      exec;          /* execution time, us */
} sched_task_t;

typedef struct {
    sched_task_t  *tasks;
    uint8_t        n;
    uint32_t       period_us;
    sched_clock_fn now;
    uint32_t       next_release;
    uint32_t       last_start;
    uint32_t       ticks;
    bool           have_last;
    volatile bool  reset_pending;
    stat16_t       late;     /* tick start - ideal release, us */
    stat16_t       period;   /* start-to-start, us */
    stat16_t       busy;     /* sum of task time + overhead per tick, us */
    uint16_t       missed;   /* release points dropped */
    uint16_t       overruns; /* ticks with busy > period */
} sched_t;

/* Returns false if the table is invalid (period 0 or offset >= period). */
bool sched_init(sched_t *s, sched_task_t *tasks, uint8_t n,
                uint32_t period_us, sched_clock_fn now);
/* Sets the first release one period from now. */
void sched_start(sched_t *s);
/* Call continuously from loop(). Returns true if a tick was executed. */
bool sched_poll(sched_t *s);
/* Clears all statistics at the start of the next tick. */
void sched_request_reset(sched_t *s);

#ifdef __cplusplus
}
#endif
#endif
