#include "pedal.h"

/* NOTE: int is 16-bit on AVR. All products are done in int32_t. */

bool pedal_raw_in_range(uint16_t raw, uint16_t min, uint16_t max)
{
    return (raw >= min) && (raw <= max);
}

uint16_t pedal_raw_to_pm(uint16_t raw, const pedal_track_cal_t *c, uint16_t deadband_pm)
{
    int32_t span = (int32_t)c->full - (int32_t)c->rest;
    int32_t pm;
    int32_t db = (int32_t)deadband_pm;

    if (span == 0) { return 0u; }
    pm = (((int32_t)raw - (int32_t)c->rest) * 1000L) / span;
    if (pm < 0) { pm = 0; }
    if (pm > 1000) { pm = 1000; }

    if (db > 0 && db < 500) {
        if (pm <= db) { return 0u; }
        if (pm >= 1000 - db) { return PEDAL_PM_MAX; }
        pm = ((pm - db) * 1000L) / (1000L - 2L * db);
    }
    return (uint16_t)pm;
}

uint16_t pedal_pm_to_raw(uint16_t pm, const pedal_track_cal_t *c, uint16_t deadband_pm)
{
    int32_t db = (deadband_pm < 500u) ? (int32_t)deadband_pm : 0;
    int32_t lin, raw;
    if (pm > 1000u) { pm = 1000u; }
    /* undo the deadband rescale, aiming at the middle of the output step */
    lin = db + (((int32_t)pm * (1000L - 2L * db)) + 500L) / 1000L;
    if (pm == 0u) { lin = 0; }
    if (pm >= 1000u) { lin = 1000; }
    raw = (int32_t)c->rest + (((int32_t)c->full - (int32_t)c->rest) * lin) / 1000L;
    /* round toward the next code so truncation in raw_to_pm lands on target */
    if (pm != 0u && pm < 1000u) { raw += ((int32_t)c->full > (int32_t)c->rest) ? 1 : -1; }
    if (raw < 0) { raw = 0; }
    if (raw > 1023) { raw = 1023; }
    return (uint16_t)raw;
}

static uint16_t abs_diff(uint16_t a, uint16_t b)
{
    return (a > b) ? (uint16_t)(a - b) : (uint16_t)(b - a);
}

pedal_cal_status_t pedal_cal_validate(const pedal_cal_t *c, const pedal_limits_t *lim)
{
    int32_t s1 = (int32_t)c->t1.full - (int32_t)c->t1.rest;
    int32_t s2 = (int32_t)c->t2.full - (int32_t)c->t2.rest;
    uint16_t a1 = abs_diff(c->t1.full, c->t1.rest);
    uint16_t a2 = abs_diff(c->t2.full, c->t2.rest);
    int32_t ratio;

    if (!pedal_raw_in_range(c->t1.rest, lim->t1_raw_min, lim->t1_raw_max) ||
        !pedal_raw_in_range(c->t1.full, lim->t1_raw_min, lim->t1_raw_max)) {
        return PEDAL_CAL_ERR_RANGE_T1;
    }
    if (!pedal_raw_in_range(c->t2.rest, lim->t2_raw_min, lim->t2_raw_max) ||
        !pedal_raw_in_range(c->t2.full, lim->t2_raw_min, lim->t2_raw_max)) {
        return PEDAL_CAL_ERR_RANGE_T2;
    }
    if (a1 < lim->t1_min_span) { return PEDAL_CAL_ERR_SPAN_T1; }
    if (a2 < lim->t2_min_span) { return PEDAL_CAL_ERR_SPAN_T2; }
    if ((s1 > 0) != (s2 > 0)) { return PEDAL_CAL_ERR_DIR; }
    ratio = ((int32_t)a2 * 1000L) / (int32_t)a1;
    if (ratio < (int32_t)lim->ratio_min_pm || ratio > (int32_t)lim->ratio_max_pm) {
        return PEDAL_CAL_ERR_RATIO;
    }
    return PEDAL_CAL_OK;
}

void pedal_capture_start(pedal_capture_t *c, uint8_t target)
{
    c->sum1 = 0u;
    c->sum2 = 0u;
    c->min1 = 0xFFFFu; c->max1 = 0u;
    c->min2 = 0xFFFFu; c->max2 = 0u;
    c->n = 0u;
    c->target = (target == 0u) ? 1u : target;
}

bool pedal_capture_add(pedal_capture_t *c, uint16_t r1, uint16_t r2)
{
    if (c->n >= c->target) { return true; }
    c->sum1 += r1;
    c->sum2 += r2;
    if (r1 < c->min1) { c->min1 = r1; }
    if (r1 > c->max1) { c->max1 = r1; }
    if (r2 < c->min2) { c->min2 = r2; }
    if (r2 > c->max2) { c->max2 = r2; }
    c->n++;
    return c->n >= c->target;
}

bool pedal_capture_result(const pedal_capture_t *c, uint16_t max_spread,
                          uint16_t *avg1, uint16_t *avg2)
{
    if (c->n == 0u) { *avg1 = 0u; *avg2 = 0u; return false; }
    *avg1 = (uint16_t)((c->sum1 + (c->n / 2u)) / c->n);
    *avg2 = (uint16_t)((c->sum2 + (c->n / 2u)) / c->n);
    return ((uint16_t)(c->max1 - c->min1) <= max_spread) &&
           ((uint16_t)(c->max2 - c->min2) <= max_spread);
}
