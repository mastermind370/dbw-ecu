#include "tinytest.h"
#include "map2d.h"
#include "cruise.h"
#include "ctrl.h"

static void test_map2d(void)
{
    static const int16_t x[3] = { 0, 100, 200 };
    static const int16_t y[2] = { 0, 10 };
    static const int16_t z[6] = { 0, 100, 200,
                                  1000, 1100, -1200 };
    map2d_t m = { x, y, z, 3, 2 };
    CHECK_EQ(map2d_lookup(&m, 0, 0), 0);
    CHECK_EQ(map2d_lookup(&m, 50, 0), 50);
    CHECK_EQ(map2d_lookup(&m, 100, 5), 600);
    CHECK_EQ(map2d_lookup(&m, 150, 10), -50);    /* 1100 -> -1200 halfway */
    CHECK_EQ(map2d_lookup(&m, -500, -9), 0);     /* clamped */
    CHECK_EQ(map2d_lookup(&m, 999, 99), -1200);  /* clamped */
    CHECK_EQ(map2d_lookup(&m, 200, 0), 200);
}

static void test_pedal_map(void)
{
    uint16_t v, p;
    int mono = 1;
    CHECK_EQ(ctrl_pedal_map(0, 0), 0);
    CHECK_EQ(ctrl_pedal_map(1000, 0), 2400);
    CHECK_EQ(ctrl_pedal_map(0, 10000), -80);
    CHECK_EQ(ctrl_pedal_map(1000, 10000), 1116);
    CHECK_EQ(ctrl_pedal_map(1000, 60000), 698);   /* beyond axis: clamped */
    /* monotonic in pedal at every speed */
    for (v = 0; v <= 16000; v += 250) {
        int16_t prev = -32768;
        for (p = 0; p <= 1000; p += 5) {
            int16_t t = ctrl_pedal_map(p, v);
            if (t < prev) { mono = 0; }
            prev = t;
        }
    }
    CHECK(mono);
}

/* crude plant: integrator (0.00774 km/h/s per Nm at 1500 kg) + constant load */
static double g_v;
static uint16_t plant(uint16_t v_c, int16_t t_nm, int16_t load_nm)
{
    if ((uint16_t)(g_v + 0.5) != v_c) { g_v = v_c; }   /* test overrode speed */
    g_v += (double)(t_nm - load_nm) * 0.774 * 0.01;    /* 0.01 km/h units, 10 ms */
    if (g_v < 0) { g_v = 0; }
    return (uint16_t)(g_v + 0.5);
}

static void test_cruise(void)
{
    cruise_t c;
    cruise_in_t in = { 10030, true, true, false, false, false, 140, -80, 1116 };
    int k;
    int16_t t = 0;

    g_v = in.speed_c;
    cruise_init(&c);
    CHECK_EQ(c.st, CR_OFF);
    CHECK_EQ(cruise_step(&c, &in), 0);
    /* SET engages at the rounded speed, bumpless */
    in.set_edge = true;
    t = cruise_step(&c, &in);
    in.set_edge = false;
    CHECK_EQ(c.st, CR_OVERRIDE);   /* driver still holding pedal at same torque */
    CHECK_EQ(c.set_c, 10000);
    CHECK(t >= 100 && t <= 150);   /* starts near the driver's torque */
    /* driver releases pedal: cruise holds speed against load */
    in.driver_nm = -80;
    for (k = 0; k < 6000; k++) {
        t = cruise_step(&c, &in);
        in.speed_c = plant(in.speed_c, t, 140);
    }
    CHECK_EQ(c.st, CR_ACTIVE);
    CHECK(in.speed_c >= 9995 && in.speed_c <= 10005);
    CHECK(t >= 135 && t <= 145);

    /* anti-windup: impossible load -> torque saturates, integrator bounded */
    for (k = 0; k < 3000; k++) {
        t = cruise_step(&c, &in);
        in.speed_c = plant(in.speed_c, t, 1500);
        if (in.speed_c < 3000) { in.speed_c = 3000; }
    }
    CHECK_EQ(t, 1116);
    CHECK(c.i_q <= 1116L * 100000L);
    /* load removed: recovers without a long windup tail */
    in.speed_c = 9000;
    for (k = 0; k < 1500; k++) {
        t = cruise_step(&c, &in);
        in.speed_c = plant(in.speed_c, t, 140);
    }
    CHECK(in.speed_c < 10300);   /* bounded overshoot */

    /* SET while active: +5 km/h, capped */
    in.set_edge = true; cruise_step(&c, &in); in.set_edge = false;
    CHECK_EQ(c.set_c, 10500);
    /* brake -> STANDBY, memory kept; RESUME */
    in.brake = true; cruise_step(&c, &in); in.brake = false;
    CHECK_EQ(c.st, CR_STANDBY);
    CHECK(c.has_mem);
    in.set_edge = true; cruise_step(&c, &in); in.set_edge = false;
    CHECK(cruise_engaged(&c));
    CHECK_EQ(c.set_c, 10500);
    /* CANCEL -> STANDBY, CANCEL again -> OFF */
    in.cancel_edge = true; cruise_step(&c, &in);
    CHECK_EQ(c.st, CR_STANDBY);
    cruise_step(&c, &in); in.cancel_edge = false;
    CHECK_EQ(c.st, CR_OFF);
    CHECK(!c.has_mem);
    /* cannot engage below 30 km/h, with brake, or with invalid speed */
    in.speed_c = 2900; in.set_edge = true; cruise_step(&c, &in);
    CHECK_EQ(c.st, CR_OFF);
    in.speed_c = 5000; in.brake = true; cruise_step(&c, &in);
    CHECK_EQ(c.st, CR_OFF);
    in.brake = false; in.speed_valid = false; cruise_step(&c, &in);
    CHECK_EQ(c.st, CR_OFF);
    in.speed_valid = true; cruise_step(&c, &in); in.set_edge = false;
    CHECK(cruise_engaged(&c));
    /* speed signal lost while active -> OFF; pedal fault -> OFF */
    in.speed_valid = false; cruise_step(&c, &in);
    CHECK_EQ(c.st, CR_OFF);
    in.speed_valid = true; in.set_edge = true; cruise_step(&c, &in); in.set_edge = false;
    in.pedal_valid = false; cruise_step(&c, &in);
    CHECK_EQ(c.st, CR_OFF);
    /* dropping below 25 km/h -> STANDBY */
    in.pedal_valid = true; in.speed_c = 5000; in.set_edge = true; cruise_step(&c, &in); in.set_edge = false;
    in.speed_c = 2400; cruise_step(&c, &in);
    CHECK_EQ(c.st, CR_STANDBY);
}

static void test_ctrl(void)
{
    ctrl_t c;
    ctrl_in_t in = { 300, true, 10000, true, false, false, false, false, INT16_MAX };
    ctrl_out_t o;
    ctrl_init(&c);
    ctrl_step(&c, &in, &o);
    CHECK_EQ(o.torque_nm, ctrl_pedal_map(300, 10000));
    CHECK_EQ(o.cruise_state, CR_OFF);
    CHECK_EQ(o.set_kmh, 0);
    /* pedal fault -> pedal treated as released (coast torque) */
    in.pedal_valid = false;
    ctrl_step(&c, &in, &o);
    CHECK_EQ(o.torque_nm, -80);
    CHECK_EQ(o.throttle_pm, 0);
    /* speed invalid: last valid speed is held for the map */
    in.pedal_valid = true; in.pedal_pm = 1000; in.speed_valid = false; in.speed_c = 0;
    ctrl_step(&c, &in, &o);
    CHECK_EQ(o.torque_nm, 1116);
    CHECK_EQ(o.throttle_pm, 465);   /* 1116/2400 */
    /* cruise output is never below driver request */
    in.speed_valid = true; in.speed_c = 10000; in.pedal_pm = 200; in.set_edge = true;
    ctrl_step(&c, &in, &o);
    in.set_edge = false;
    CHECK_EQ(o.set_kmh, 100);
    in.pedal_pm = 900;
    ctrl_step(&c, &in, &o);
    CHECK_EQ(o.cruise_state, CR_OVERRIDE);
    CHECK_EQ(o.torque_nm, o.driver_nm);
    /* safety limits: limp-home cap and cruise inhibit */
    in.torque_max_nm = 400;
    ctrl_step(&c, &in, &o);
    CHECK_EQ(o.torque_nm, 400);
    in.cruise_inhibit = true;
    ctrl_step(&c, &in, &o);
    CHECK_EQ(o.cruise_state, CR_OFF);
    CHECK_EQ(o.set_kmh, 0);
}

void test_control(void)
{
    test_map2d();
    test_pedal_map();
    test_cruise();
    test_ctrl();
}
