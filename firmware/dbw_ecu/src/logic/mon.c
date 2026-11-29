#include "mon.h"

void mon_reset(mon_t *m)
{
    m->ctr = 0;
    m->state = MON_UNKNOWN;
}

mon_event_t mon_report(mon_t *m, bool failed, int16_t inc, int16_t dec,
                       int16_t fail_thr, int16_t pass_thr, bool jump)
{
    if (failed) {
        if (jump && m->ctr < 0) { m->ctr = 0; }
        m->ctr = (m->ctr > (int16_t)(fail_thr - inc)) ? fail_thr : (int16_t)(m->ctr + inc);
        if (m->ctr >= fail_thr && m->state != MON_FAILED) {
            m->state = MON_FAILED;
            return MON_EV_FAILED;
        }
    } else {
        if (jump && m->ctr > 0) { m->ctr = 0; }
        m->ctr = (m->ctr < (int16_t)(pass_thr + dec)) ? pass_thr : (int16_t)(m->ctr - dec);
        if (m->ctr <= pass_thr && m->state != MON_PASSED) {
            m->state = MON_PASSED;
            return MON_EV_PASSED;
        }
    }
    return MON_EV_NONE;
}
