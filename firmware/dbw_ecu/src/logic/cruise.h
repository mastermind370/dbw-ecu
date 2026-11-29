/* cruise.h - cruise control: state machine + fixed-point PI (pure logic).
 *
 * States: OFF (no memory) -> ACTIVE <-> OVERRIDE, ACTIVE -> STANDBY (memory)
 *   OFF     + SET               -> ACTIVE, set = current speed (rounded to 1 km/h)
 *   ACTIVE  + SET               -> set += CRUISE_SET_STEP_C
 *   ACTIVE  + CANCEL/brake/slow -> STANDBY (set speed remembered)
 *   STANDBY + SET               -> ACTIVE, resume to remembered set speed
 *   STANDBY + CANCEL            -> OFF
 *   any     + pedal fault or speed signal invalid -> OFF
 *   ACTIVE <-> OVERRIDE while the driver's pedal torque exceeds cruise torque
 * Engage needs: speed valid, pedal valid, no brake, speed >= CRUISE_MIN_C.
 *
 * Controller (runs every 10 ms):
 *   ref ramps to set at CRUISE_REF_RATE_C per tick (limits acceleration)
 *   e = ref - v [0.01 km/h];  T = Kp*e + I + FF;  I += Ki*e*dt
 *   FF = +-CRUISE_FF_NM while the reference is ramping (acceleration feed-forward)
 *   Units: e [0.01 km/h], P [mNm], I [1e-5 Nm] (int32, no overflow for |T| <= 21 kNm)
 *   Anti-windup: conditional integration (no integration while the output is
 *   saturated in the direction of the error, or in OVERRIDE) + I clamped to
 *   the actuator limits. Bumpless engage: I starts at the driver's torque.
 */
#ifndef DBW_CRUISE_H
#define DBW_CRUISE_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Tuning (see README / SIL results) */
#define CRUISE_KP_MNM        800    /* mNm per 0.01 km/h  = 80 Nm per km/h */
#define CRUISE_KI_Q          250    /* 1e-5 Nm per 0.01 km/h per tick = 25 Nm/(km/h*s) */
#define CRUISE_E_CLAMP_C     3000   /* error clamp for P and I, 30 km/h */
#define CRUISE_REF_RATE_C    2      /* 0.02 km/h per tick = 2 km/h/s (0.56 m/s^2) */
#define CRUISE_FF_NM         258    /* accel feed-forward while ramping: m*r*a = 1500*0.31*0.556 */
#define CRUISE_SET_STEP_C    500u   /* SET while active: +5 km/h */
#define CRUISE_MIN_C         3000u  /* 30 km/h engage threshold */
#define CRUISE_DROP_C        2500u  /* 25 km/h: drop to STANDBY below this */
#define CRUISE_MAX_C         18000u /* 180 km/h */
#define CRUISE_T_MAX_NM      2000   /* never request more than this */

typedef enum { CR_OFF = 0, CR_STANDBY = 1, CR_ACTIVE = 2, CR_OVERRIDE = 3 } cr_state_t;

typedef struct {
    uint16_t speed_c;     /* vehicle speed, 0.01 km/h */
    bool     speed_valid;
    bool     pedal_valid;
    bool     brake;
    bool     set_edge;    /* SET/RESUME pressed (rising edge) */
    bool     cancel_edge;
    int16_t  driver_nm;   /* torque from the pedal map */
    int16_t  t_min_nm;    /* actuator limits at the current speed */
    int16_t  t_max_nm;
} cruise_in_t;

typedef struct {
    cr_state_t st;
    bool       has_mem;
    uint16_t   set_c;
    int32_t    ref_c;
    int32_t    i_q;       /* integrator, 1e-5 Nm */
    int16_t    out_nm;    /* last cruise torque */
} cruise_t;

void    cruise_init(cruise_t *c);
/* Returns the cruise torque request (only meaningful in ACTIVE/OVERRIDE). */
int16_t cruise_step(cruise_t *c, const cruise_in_t *in);
bool    cruise_engaged(const cruise_t *c);  /* ACTIVE or OVERRIDE */

#ifdef __cplusplus
}
#endif
#endif
