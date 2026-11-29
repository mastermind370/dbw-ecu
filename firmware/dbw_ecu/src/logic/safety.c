#include "safety.h"
#include "../params.h"

#define BIT(i) ((uint16_t)(1u << (i)))

static void ev(safety_out_t *o, uint8_t idx, mon_event_t e)
{
    if (e == MON_EV_FAILED) { o->ev_fail |= BIT(idx); }
    else if (e == MON_EV_PASSED) { o->ev_pass |= BIT(idx); }
}

/* time-based: N consecutive failed samples -> FAILED, M passed -> PASSED */
static void timed(safety_t *s, safety_out_t *o, uint8_t idx, bool failed, int16_t n, int16_t m)
{
    ev(o, idx, mon_report(&s->mon[idx], failed, 1, 1, n, (int16_t)-m, true));
}

/* counter-based: +inc per bad, -1 per good, fail at 100, pass at 0 */
static void counted(safety_t *s, safety_out_t *o, uint8_t idx, uint8_t bad, uint8_t good, int16_t inc)
{
    uint8_t k;
    for (k = 0u; k < bad; k++) { ev(o, idx, mon_report(&s->mon[idx], true, inc, 1, 100, 0, false)); }
    for (k = 0u; k < good; k++) { ev(o, idx, mon_report(&s->mon[idx], false, inc, 1, 100, 0, false)); }
}

static bool failed_now(const safety_t *s, uint8_t idx)
{
    return s->mon[idx].state == MON_FAILED;
}

void safety_init(safety_t *s, bool wdt_reset, uint8_t wdt_count, bool cal_invalid,
                 safety_out_t *out)
{
    uint8_t i;
    for (i = 0u; i < DTC_COUNT; i++) { mon_reset(&s->mon[i]); }
    s->latched = 0u;
    s->state = SAFETY_NORMAL;
    s->bto = false;
    s->stop_latched = false;
    out->ev_fail = 0u;
    out->ev_pass = 0u;
    if (wdt_reset) {
        s->mon[DTC_WDT].state = MON_FAILED;
        s->latched |= BIT(DTC_WDT);
        out->ev_fail |= BIT(DTC_WDT);
        s->state = SAFETY_DEGRADED;
        if (wdt_count >= 2u) { s->stop_latched = true; s->state = SAFETY_SAFE_STOP; }
    }
    if (cal_invalid) {
        s->mon[DTC_CAL].state = MON_FAILED;
        s->latched |= BIT(DTC_CAL);
        out->ev_fail |= BIT(DTC_CAL);
        if (s->state == SAFETY_NORMAL) { s->state = SAFETY_DEGRADED; }
    }
}

void safety_clear(safety_t *s)
{
    uint8_t i;
    for (i = 0u; i < DTC_COUNT; i++) { mon_reset(&s->mon[i]); }
    s->latched = 0u;
    s->stop_latched = false;
    s->bto = false;
    s->state = SAFETY_NORMAL;
}

bool safety_speed_plausible(uint16_t prev_c, uint16_t new_c, uint8_t frames)
{
    uint16_t d = (new_c > prev_c) ? (uint16_t)(new_c - prev_c) : (uint16_t)(prev_c - new_c);
    if (frames == 0u) { frames = 1u; }
    if (new_c > SAFETY_SPEED_MAX_C) { return false; }
    return (uint32_t)d <= (uint32_t)SAFETY_SPEED_STEP_C * frames;
}

void safety_step(safety_t *s, const safety_in_t *in, safety_out_t *o)
{
    bool v1 = in->raw1 >= T1_RAW_MIN && in->raw1 <= T1_RAW_MAX;
    bool v2 = in->raw2 >= T2_RAW_MIN && in->raw2 <= T2_RAW_MAX;
    uint16_t pm;
    uint16_t failed = 0u;
    uint8_t i;

    o->ev_fail = 0u;
    o->ev_pass = 0u;

    /* ---- monitors ---- */
    timed(s, o, DTC_APP1_LOW, in->raw1 < T1_RAW_MIN, SAFETY_APP_OOR_FAIL, SAFETY_APP_OOR_FAIL);
    timed(s, o, DTC_APP1_HIGH, in->raw1 > T1_RAW_MAX, SAFETY_APP_OOR_FAIL, SAFETY_APP_OOR_FAIL);
    timed(s, o, DTC_APP2_LOW, in->raw2 < T2_RAW_MIN, SAFETY_APP_OOR_FAIL, SAFETY_APP_OOR_FAIL);
    timed(s, o, DTC_APP2_HIGH, in->raw2 > T2_RAW_MAX, SAFETY_APP_OOR_FAIL, SAFETY_APP_OOR_FAIL);
    if (v1 && v2) {   /* correlation is only testable with both tracks in range */
        uint16_t d = (in->pm1 > in->pm2) ? (uint16_t)(in->pm1 - in->pm2) : (uint16_t)(in->pm2 - in->pm1);
        timed(s, o, DTC_APP_CORR, d > SAFETY_CORR_PM, SAFETY_APP_CORR_FAIL, SAFETY_APP_CORR_FAIL);
    }
    timed(s, o, DTC_SPEED_LOST, in->speed_timeout, 1, SAFETY_SPEED_HEAL);
    counted(s, o, DTC_SPEED_E2E, in->e2e_bad, in->e2e_good, 20);    /* 5 bad in a row */
    counted(s, o, DTC_SPEED_PLAUS, in->plaus_bad, in->plaus_good, 34); /* 3 bad in a row */
    counted(s, o, DTC_OVERRUN, in->overrun ? 1u : 0u, in->overrun ? 0u : 1u, 34);

    for (i = 0u; i < DTC_COUNT; i++) {
        if (failed_now(s, i)) { failed |= BIT(i); }
    }
    s->latched |= (uint16_t)(o->ev_fail & SAFETY_LATCH_MASK);
    /* WDT and CAL faults come from boot and have no running monitor */
    failed |= (uint16_t)(s->latched & (BIT(DTC_WDT) | BIT(DTC_CAL)));

    /* ---- pedal arbitration (per sample) ---- */
    if (s->latched & (BIT(DTC_APP1_LOW) | BIT(DTC_APP1_HIGH))) { v1 = false; }
    if (s->latched & (BIT(DTC_APP2_LOW) | BIT(DTC_APP2_HIGH))) { v2 = false; }
    if (v1 && v2)  { pm = (in->pm1 < in->pm2) ? in->pm1 : in->pm2; }
    else if (v1)   { pm = in->pm1; }
    else if (v2)   { pm = in->pm2; }
    else           { pm = 0u; }
    o->pedal_valid = v1 || v2;

    /* ---- brake-throttle override ---- */
    {
        mon_event_t e = mon_report(&s->mon[DTC_BTO], in->brake && pm > SAFETY_BTO_ON_PM,
                                   1, 1, SAFETY_BTO_FAIL, 0, true);
        if (e == MON_EV_FAILED && !s->bto) { s->bto = true; o->ev_fail |= BIT(DTC_BTO); }
        if (s->bto && pm < SAFETY_BTO_OFF_PM) {
            s->bto = false;
            o->ev_pass |= BIT(DTC_BTO);
            s->mon[DTC_BTO].state = MON_PASSED;
        }
        if (s->bto) { failed |= BIT(DTC_BTO); pm = 0u; }
        else        { failed &= (uint16_t)~BIT(DTC_BTO); }
    }

    /* ---- state machine ---- */
    {
        bool t1_dead = (s->latched & (BIT(DTC_APP1_LOW) | BIT(DTC_APP1_HIGH))) != 0u;
        bool t2_dead = (s->latched & (BIT(DTC_APP2_LOW) | BIT(DTC_APP2_HIGH))) != 0u;
        bool degrade = (s->latched & SAFETY_LATCH_MASK) != 0u || (failed & SAFETY_RECOV_MASK) != 0u;
        /* recoverable faults must also be positively healed (not just "not failed") */
        for (i = 0u; i < DTC_COUNT; i++) {
            if ((SAFETY_RECOV_MASK & BIT(i)) && s->mon[i].state == MON_FAILED) { degrade = true; }
        }
        if (t1_dead && t2_dead) { s->stop_latched = true; }
        if (s->stop_latched) {
            s->state = SAFETY_SAFE_STOP;
        } else if (degrade) {
            s->state = SAFETY_DEGRADED;
        } else if (s->state == SAFETY_DEGRADED) {
            if (pm < SAFETY_RELEASED_PM) { s->state = SAFETY_NORMAL; }  /* no torque step */
        } else {
            s->state = SAFETY_NORMAL;
        }
    }

    o->state = s->state;
    o->bto = s->bto;
    o->failed = failed;
    o->latched = s->latched;
    o->speed_usable = !(failed & (BIT(DTC_SPEED_E2E) | BIT(DTC_SPEED_PLAUS)));
    o->cruise_inhibit = s->state != SAFETY_NORMAL;
    if (s->state == SAFETY_SAFE_STOP) {
        o->pedal_pm = 0u;
        o->pedal_valid = false;
        o->torque_max_nm = 0;
    } else {
        o->pedal_pm = pm;
        o->torque_max_nm = (s->state == SAFETY_DEGRADED) ? SAFETY_LIMP_T_NM : INT16_MAX;
    }
}
