#include "ctrl.h"
#include "map2d.h"
#include "pedal_map_table.h"

static const map2d_t k_pmap = { k_pmap_x, k_pmap_y, k_pmap_z, PMAP_NX, PMAP_NY };

void ctrl_init(ctrl_t *c)
{
    cruise_init(&c->cr);
    c->speed_c = 0u;
}

int16_t ctrl_pedal_map(uint16_t pedal_pm, uint16_t speed_c)
{
    int16_t v_dkmh = (int16_t)((speed_c > 30000u) ? 3000u : (uint16_t)(speed_c / 10u));
    int16_t p = (int16_t)((pedal_pm > 1000u) ? 1000u : pedal_pm);
    return map2d_lookup(&k_pmap, p, v_dkmh);
}

static uint8_t to_kmh(int32_t c)
{
    int32_t k = (c + 50) / 100;
    return (uint8_t)((k < 0) ? 0 : ((k > 255) ? 255 : k));
}

void ctrl_step(ctrl_t *c, const ctrl_in_t *in, ctrl_out_t *out)
{
    cruise_in_t ci;
    int16_t req;

    if (in->speed_valid) { c->speed_c = in->speed_c; }

    out->driver_nm = ctrl_pedal_map(in->pedal_valid ? in->pedal_pm : 0u, c->speed_c);

    ci.speed_c = c->speed_c;
    ci.speed_valid = in->speed_valid && !in->cruise_inhibit;
    ci.pedal_valid = in->pedal_valid;
    ci.brake = in->brake;
    ci.set_edge = in->set_edge;
    ci.cancel_edge = in->cancel_edge;
    ci.driver_nm = out->driver_nm;
    ci.t_min_nm = ctrl_pedal_map(0u, c->speed_c);
    ci.t_max_nm = ctrl_pedal_map(1000u, c->speed_c);
    out->cruise_nm = cruise_step(&c->cr, &ci);

    req = out->driver_nm;
    if (cruise_engaged(&c->cr) && out->cruise_nm > req) { req = out->cruise_nm; }
    if (req > in->torque_max_nm) { req = in->torque_max_nm; }
    out->torque_nm = req;
    out->cruise_state = (uint8_t)c->cr.st;
    out->set_kmh = c->cr.has_mem ? to_kmh((int32_t)c->cr.set_c) : 0u;
    out->ref_kmh = cruise_engaged(&c->cr) ? to_kmh(c->cr.ref_c) : 0u;
    out->throttle_pm = (req <= 0) ? 0u
                     : (uint16_t)(((int32_t)req * 1000L) / CTRL_T_FULL_NM);
    if (out->throttle_pm > 1000u) { out->throttle_pm = 1000u; }
}
