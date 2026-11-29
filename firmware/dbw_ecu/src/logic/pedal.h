/* pedal.h - accelerator pedal (APP) signal processing (pure logic).
 *
 * Two tracks, each with a two-point calibration (raw ADC at rest and at
 * full travel). Output is permille (0..1000). Calibrations in either
 * direction (full < rest) are supported.
 */
#ifndef DBW_PEDAL_H
#define DBW_PEDAL_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PEDAL_PM_MAX 1000u

typedef struct {
    uint16_t rest;  /* raw ADC, pedal released */
    uint16_t full;  /* raw ADC, pedal fully pressed */
} pedal_track_cal_t;

typedef struct {
    pedal_track_cal_t t1;
    pedal_track_cal_t t2;
} pedal_cal_t;

typedef struct {
    uint16_t t1_raw_min, t1_raw_max;  /* electrical valid range, track 1 */
    uint16_t t2_raw_min, t2_raw_max;  /* electrical valid range, track 2 */
    uint16_t t1_min_span, t2_min_span;
    uint16_t ratio_min_pm, ratio_max_pm; /* span2/span1 in permille */
} pedal_limits_t;

typedef enum {
    PEDAL_CAL_OK = 0,
    PEDAL_CAL_ERR_RANGE_T1 = 1,  /* an endpoint is outside the valid range */
    PEDAL_CAL_ERR_RANGE_T2 = 2,
    PEDAL_CAL_ERR_SPAN_T1 = 3,   /* travel too small */
    PEDAL_CAL_ERR_SPAN_T2 = 4,
    PEDAL_CAL_ERR_DIR = 5,       /* tracks move in opposite directions */
    PEDAL_CAL_ERR_RATIO = 6      /* track 2 not ~half of track 1 */
} pedal_cal_status_t;

bool pedal_raw_in_range(uint16_t raw, uint16_t min, uint16_t max);

/* Linear map raw -> 0..1000 permille, clamped; then a deadband of
 * `deadband_pm` at both ends with re-scaling so output still spans 0..1000. */
uint16_t pedal_raw_to_pm(uint16_t raw, const pedal_track_cal_t *c, uint16_t deadband_pm);

/* Inverse of pedal_raw_to_pm (within +-2 permille): used to turn an injected
 * pedal position into raw ADC values, so injected pedals pass through the
 * same range/plausibility monitors as the real sensor. */
uint16_t pedal_pm_to_raw(uint16_t pm, const pedal_track_cal_t *c, uint16_t deadband_pm);

pedal_cal_status_t pedal_cal_validate(const pedal_cal_t *c, const pedal_limits_t *lim);

/* Calibration capture: averages N samples per track, checks stability. */
typedef struct {
    uint32_t sum1, sum2;
    uint16_t min1, max1, min2, max2;
    uint8_t  n, target;
} pedal_capture_t;

void pedal_capture_start(pedal_capture_t *c, uint8_t target);
/* Returns true when `target` samples have been collected. */
bool pedal_capture_add(pedal_capture_t *c, uint16_t r1, uint16_t r2);
/* Returns true if stable (spread <= max_spread on both tracks). */
bool pedal_capture_result(const pedal_capture_t *c, uint16_t max_spread,
                          uint16_t *avg1, uint16_t *avg2);

#ifdef __cplusplus
}
#endif
#endif
