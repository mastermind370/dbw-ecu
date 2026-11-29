/* sil_api.c - software-in-the-loop wrapper: exposes the firmware's pure
 * control logic (debounce + ctrl_step) to Python via ctypes, so the vehicle
 * model can drive the real controller code faster than real time. */
#include "ctrl.h"
#include "debounce.h"
#include "../../firmware/dbw_ecu/src/params.h"

static ctrl_t s_ctrl;
static debounce_t s_brake, s_set, s_cancel;

void sil_reset(void)
{
    ctrl_init(&s_ctrl);
    debounce_init(&s_brake, DEBOUNCE_TICKS, false);
    debounce_init(&s_set, DEBOUNCE_TICKS, false);
    debounce_init(&s_cancel, DEBOUNCE_TICKS, false);
}

/* One 10 ms control tick. Buttons are raw (pressed = 1), debounced here
 * exactly as in the firmware. out[7]: torque, driver, cruise, state,
 * set_kmh, ref_kmh, throttle_pm */
void sil_step(int pedal_pm, int pedal_valid, int speed_c, int speed_valid,
              int brake, int set, int cancel, int *out)
{
    ctrl_in_t in;
    ctrl_out_t o;
    in.brake = debounce_update(&s_brake, brake != 0);
    debounce_update(&s_set, set != 0);
    debounce_update(&s_cancel, cancel != 0);
    in.set_edge = s_set.changed && s_set.stable;
    in.cancel_edge = s_cancel.changed && s_cancel.stable;
    in.pedal_pm = (uint16_t)pedal_pm;
    in.pedal_valid = pedal_valid != 0;
    in.speed_c = (uint16_t)speed_c;
    in.speed_valid = speed_valid != 0;
    in.cruise_inhibit = false;
    in.torque_max_nm = INT16_MAX;
    ctrl_step(&s_ctrl, &in, &o);
    out[0] = o.torque_nm;
    out[1] = o.driver_nm;
    out[2] = o.cruise_nm;
    out[3] = o.cruise_state;
    out[4] = o.set_kmh;
    out[5] = o.ref_kmh;
    out[6] = o.throttle_pm;
}

int sil_pedal_map(int pedal_pm, int speed_c)
{
    return ctrl_pedal_map((uint16_t)pedal_pm, (uint16_t)speed_c);
}
