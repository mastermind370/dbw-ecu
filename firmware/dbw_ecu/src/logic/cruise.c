#include "cruise.h"

#define Q_PER_NM   100000L   /* integrator units per Nm */
#define Q_PER_MNM  100L

void cruise_init(cruise_t *c)
{
    c->st = CR_OFF;
    c->has_mem = false;
    c->set_c = 0u;
    c->ref_c = 0;
    c->i_q = 0;
    c->out_nm = 0;
}

bool cruise_engaged(const cruise_t *c)
{
    return c->st == CR_ACTIVE || c->st == CR_OVERRIDE;
}

static int32_t clamp32(int32_t v, int32_t lo, int32_t hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static int32_t div_round(int32_t n, int32_t d)  /* d > 0 */
{
    return (n >= 0) ? (n + d / 2) / d : -((-n + d / 2) / d);
}

static void engage(cruise_t *c, const cruise_in_t *in)
{
    c->st = CR_ACTIVE;
    c->has_mem = true;
    c->ref_c = (int32_t)in->speed_c;       /* ramp from where we are ... */
    if (c->ref_c - (int32_t)c->set_c <= 100 && (int32_t)c->set_c - c->ref_c <= 100) {
        c->ref_c = (int32_t)c->set_c;      /* ... unless within 1 km/h: no ramp/FF */
    }
    c->i_q = (int32_t)in->driver_nm * Q_PER_NM;  /* bumpless transfer */
}

int16_t cruise_step(cruise_t *c, const cruise_in_t *in)
{
    bool can_engage = in->speed_valid && in->pedal_valid && !in->brake &&
                      in->speed_c >= CRUISE_MIN_C && in->speed_c <= CRUISE_MAX_C;
    int32_t tmax = (in->t_max_nm < CRUISE_T_MAX_NM) ? in->t_max_nm : CRUISE_T_MAX_NM;
    int32_t tmin = in->t_min_nm;
    int32_t e, p_mnm, u_mnm, u_nm;
    int32_t ff_mnm = 0;

    /* ---- state machine ---- */
    if (!in->pedal_valid || !in->speed_valid) {
        c->st = CR_OFF;
        c->has_mem = false;
    } else if (cruise_engaged(c)) {
        if (in->brake || in->cancel_edge || in->speed_c < CRUISE_DROP_C) {
            c->st = CR_STANDBY;
        } else if (in->set_edge) {
            uint32_t s = (uint32_t)c->set_c + CRUISE_SET_STEP_C;
            c->set_c = (uint16_t)((s > CRUISE_MAX_C) ? CRUISE_MAX_C : s);
        }
    } else if (c->st == CR_STANDBY) {
        if (in->cancel_edge) {
            c->st = CR_OFF;
            c->has_mem = false;
        } else if (in->set_edge && can_engage && c->has_mem) {
            engage(c, in);
        }
    } else { /* OFF */
        if (in->set_edge && can_engage) {
            c->set_c = (uint16_t)(((uint32_t)in->speed_c + 50u) / 100u * 100u);
            if (c->set_c < CRUISE_MIN_C) { c->set_c = CRUISE_MIN_C; }
            engage(c, in);
        }
    }

    if (!cruise_engaged(c)) {
        c->out_nm = 0;
        return 0;
    }

    /* ---- reference ramp ---- */
    if (c->ref_c < (int32_t)c->set_c) {
        ff_mnm = (int32_t)CRUISE_FF_NM * 1000L;
        c->ref_c += CRUISE_REF_RATE_C;
        if (c->ref_c > (int32_t)c->set_c) { c->ref_c = (int32_t)c->set_c; }
    } else if (c->ref_c > (int32_t)c->set_c) {
        ff_mnm = -(int32_t)CRUISE_FF_NM * 1000L;
        c->ref_c -= CRUISE_REF_RATE_C;
        if (c->ref_c < (int32_t)c->set_c) { c->ref_c = (int32_t)c->set_c; }
    }

    /* ---- PI ---- */
    e = clamp32(c->ref_c - (int32_t)in->speed_c, -CRUISE_E_CLAMP_C, CRUISE_E_CLAMP_C);
    p_mnm = e * CRUISE_KP_MNM + ff_mnm;
    u_mnm = p_mnm + c->i_q / Q_PER_MNM;
    {
        bool sat_hi = u_mnm >= tmax * 1000L;
        bool sat_lo = u_mnm <= tmin * 1000L;
        bool override = (int32_t)in->driver_nm > div_round(u_mnm, 1000L);
        if (!override && !(sat_hi && e > 0) && !(sat_lo && e < 0)) {
            c->i_q += e * CRUISE_KI_Q;
        }
        c->i_q = clamp32(c->i_q, tmin * Q_PER_NM, tmax * Q_PER_NM);
        u_mnm = p_mnm + c->i_q / Q_PER_MNM;
        u_nm = clamp32(div_round(u_mnm, 1000L), tmin, tmax);
        c->st = ((int32_t)in->driver_nm > u_nm) ? CR_OVERRIDE : CR_ACTIVE;
    }
    c->out_nm = (int16_t)u_nm;
    return c->out_nm;
}
