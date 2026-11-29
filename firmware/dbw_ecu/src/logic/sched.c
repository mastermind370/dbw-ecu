#include "sched.h"

static void reset_stats(sched_t *s)
{
    uint8_t i;
    stat16_reset(&s->late);
    stat16_reset(&s->period);
    stat16_reset(&s->busy);
    s->missed = 0u;
    s->overruns = 0u;
    s->ticks = 0u;
    s->have_last = false;
    for (i = 0u; i < s->n; i++) {
        stat16_reset(&s->tasks[i].exec);
        s->tasks[i].budget_viol = 0u;
    }
}

bool sched_init(sched_t *s, sched_task_t *tasks, uint8_t n,
                uint32_t period_us, sched_clock_fn now)
{
    uint8_t i;
    if (s == 0 || tasks == 0 || now == 0 || period_us == 0u) { return false; }
    for (i = 0u; i < n; i++) {
        if (tasks[i].fn == 0 || tasks[i].period_ticks == 0u ||
            tasks[i].offset_ticks >= tasks[i].period_ticks) {
            return false;
        }
        tasks[i].countdown = tasks[i].offset_ticks;
    }
    s->tasks = tasks;
    s->n = n;
    s->period_us = period_us;
    s->now = now;
    s->next_release = 0u;
    s->last_start = 0u;
    s->reset_pending = false;
    reset_stats(s);
    return true;
}

void sched_start(sched_t *s)
{
    s->next_release = s->now() + s->period_us;
    s->have_last = false;
}

void sched_request_reset(sched_t *s)
{
    s->reset_pending = true;
}

bool sched_poll(sched_t *s)
{
    uint32_t start = s->now();
    uint32_t late;
    uint32_t busy;
    uint8_t i;

    /* Wrap-safe "has the release time been reached?" */
    if ((int32_t)(start - s->next_release) < 0) { return false; }

    if (s->reset_pending) {
        s->reset_pending = false;
        reset_stats(s);
    }

    late = start - s->next_release;
    if (late >= s->period_us) {
        uint32_t skip = late / s->period_us;
        uint32_t m = (uint32_t)s->missed + skip;
        s->missed = sat_u16(m);
        s->next_release += skip * s->period_us;
        late -= skip * s->period_us;
    }
    stat16_add(&s->late, sat_u16(late));
    if (s->have_last) {
        stat16_add(&s->period, sat_u16(start - s->last_start));
    }
    s->last_start = start;
    s->have_last = true;

    for (i = 0u; i < s->n; i++) {
        sched_task_t *t = &s->tasks[i];
        if (t->countdown == 0u) {
            uint32_t t0;
            uint16_t dt;
            t->countdown = (uint16_t)(t->period_ticks - 1u);
            t0 = s->now();
            t->fn();
            dt = sat_u16(s->now() - t0);
            stat16_add(&t->exec, dt);
            if (t->budget_us != 0u && dt > t->budget_us && t->budget_viol < 0xFFFFu) {
                t->budget_viol++;
            }
        } else {
            t->countdown--;
        }
    }

    busy = s->now() - start;
    stat16_add(&s->busy, sat_u16(busy));
    if (busy > s->period_us && s->overruns < 0xFFFFu) { s->overruns++; }

    s->ticks++;
    s->next_release += s->period_us;
    return true;
}
