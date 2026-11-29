/* safety.h - fault monitors, pedal arbitration, brake-throttle override and
 * the safe-state machine (pure logic, called every 10 ms).
 * See docs/safety_requirements.md for the requirement IDs (SR-xx).
 *
 * States
 *   NORMAL    full function
 *   DEGRADED  limp home: wheel torque <= SAFETY_LIMP_T_NM, cruise unavailable
 *   SAFE_STOP no propulsion: pedal ignored, torque <= 0 (engine braking),
 *             throttle closed, cruise off. Latched.
 * Transitions
 *   NORMAL/DEGRADED -> SAFE_STOP : both pedal tracks failed, or >= 2
 *                                  consecutive watchdog resets
 *   NORMAL -> DEGRADED            : any other MIL fault qualified
 *   DEGRADED -> NORMAL            : no latched fault, all recoverable faults
 *                                  healed, AND pedal released (< 5 %)
 *   Latched for the operation cycle (cleared only by power cycle/reset or by
 *   UDS 0x14 at standstill): pedal faults, watchdog, calibration, SAFE_STOP.
 *   Recoverable: speed signal lost/invalid/implausible, scheduler overrun.
 * Pedal arbitration (every sample, before qualification): a track whose raw
 * value is out of range is not used; with both tracks in range the LOWER of
 * the two is used; no usable track -> pedal invalid (treated as released).
 * BTO: brake + pedal > 10 % for 20 ms -> pedal forced to 0 until it is
 * released below 5 % (P2299 event, no MIL). */
#ifndef DBW_SAFETY_H
#define DBW_SAFETY_H

#include <stdint.h>
#include <stdbool.h>
#include "mon.h"
#include "dtc.h"

#ifdef __cplusplus
extern "C" {
#endif

enum { SAFETY_NORMAL = 0, SAFETY_DEGRADED = 1, SAFETY_SAFE_STOP = 2 };

#define SAFETY_LIMP_T_NM     400
#define SAFETY_CORR_PM       100u  /* track disagreement threshold, 10 % */
#define SAFETY_BTO_ON_PM     100u
#define SAFETY_BTO_OFF_PM    50u
#define SAFETY_RELEASED_PM   50u
#define SAFETY_SPEED_MAX_C   30000u /* 300 km/h */
#define SAFETY_SPEED_STEP_C  500u   /* 5 km/h per 10 ms frame (~14 m/s^2) */

/* debounce (ticks of 10 ms unless stated) */
#define SAFETY_APP_OOR_FAIL  3      /* 30 ms */
#define SAFETY_APP_CORR_FAIL 10     /* 100 ms */
#define SAFETY_BTO_FAIL      2      /* 20 ms after debounced brake */
#define SAFETY_SPEED_HEAL    100    /* 1 s of good frames */

#define SAFETY_LATCH_MASK ((uint16_t)((1u << DTC_APP1_LOW) | (1u << DTC_APP1_HIGH) | \
    (1u << DTC_APP2_LOW) | (1u << DTC_APP2_HIGH) | (1u << DTC_APP_CORR) | \
    (1u << DTC_WDT) | (1u << DTC_CAL)))
#define SAFETY_RECOV_MASK ((uint16_t)((1u << DTC_SPEED_LOST) | (1u << DTC_SPEED_E2E) | \
    (1u << DTC_SPEED_PLAUS) | (1u << DTC_OVERRUN)))

typedef struct {
    uint16_t raw1, raw2;      /* ADC counts (or injected) */
    uint16_t pm1, pm2;        /* calibrated, permille */
    bool     brake;           /* debounced */
    bool     speed_timeout;   /* no valid VEH_Speed for > timeout */
    uint8_t  e2e_bad, e2e_good;     /* VEH_Speed frames this tick */
    uint8_t  plaus_bad, plaus_good; /* speed plausibility results this tick */
    bool     overrun;         /* scheduler overrun / missed release since last tick */
} safety_in_t;

typedef struct {
    uint8_t  state;
    uint16_t pedal_pm;        /* arbitrated pedal for the control law */
    bool     pedal_valid;
    bool     bto;
    bool     cruise_inhibit;
    bool     speed_usable;    /* speed signal may be used (E2E/plausibility OK) */
    int16_t  torque_max_nm;
    uint16_t failed;          /* currently failed, bit per DTC index */
    uint16_t latched;
    uint16_t ev_fail, ev_pass;/* qualification events this step */
} safety_out_t;

typedef struct {
    mon_t    mon[DTC_COUNT];
    uint16_t latched;
    uint8_t  state;
    bool     bto;
    bool     stop_latched;
} safety_t;

/* Boot: records start-up faults (watchdog reset, invalid calibration). */
void safety_init(safety_t *s, bool wdt_reset, uint8_t wdt_count, bool cal_invalid,
                 safety_out_t *out);
void safety_step(safety_t *s, const safety_in_t *in, safety_out_t *out);
/* UDS 0x14: forget latched faults and re-qualify everything. */
void safety_clear(safety_t *s);
bool safety_speed_plausible(uint16_t prev_c, uint16_t new_c, uint8_t frames);

#ifdef __cplusplus
}
#endif
#endif
