#include <string.h>
#include "tinytest.h"
#include "mon.h"
#include "dtc.h"
#include "safety.h"
#include "isotp.h"
#include "uds.h"

#define BIT(i) ((uint16_t)(1u << (i)))

static void test_mon(void)
{
    mon_t m;
    int k;
    mon_reset(&m);
    /* time-based: 3 consecutive failed samples */
    CHECK_EQ(mon_report(&m, true, 1, 1, 3, -3, true), MON_EV_NONE);
    CHECK_EQ(mon_report(&m, true, 1, 1, 3, -3, true), MON_EV_NONE);
    CHECK_EQ(mon_report(&m, false, 1, 1, 3, -3, true), MON_EV_NONE);  /* glitch: jump to 0 */
    CHECK_EQ(mon_report(&m, true, 1, 1, 3, -3, true), MON_EV_NONE);
    CHECK_EQ(mon_report(&m, true, 1, 1, 3, -3, true), MON_EV_NONE);
    CHECK_EQ(mon_report(&m, true, 1, 1, 3, -3, true), MON_EV_FAILED);
    CHECK_EQ(mon_report(&m, true, 1, 1, 3, -3, true), MON_EV_NONE);   /* event only once */
    CHECK_EQ(mon_report(&m, false, 1, 1, 3, -3, true), MON_EV_NONE);
    CHECK_EQ(mon_report(&m, false, 1, 1, 3, -3, true), MON_EV_NONE);
    CHECK_EQ(mon_report(&m, false, 1, 1, 3, -3, true), MON_EV_PASSED);
    /* counter-based (+20/-1): 5 bad in a row fail; 1 bad per 25 good never fails */
    mon_reset(&m);
    for (k = 0; k < 4; k++) { CHECK_EQ(mon_report(&m, true, 20, 1, 100, 0, false), MON_EV_NONE); }
    CHECK_EQ(mon_report(&m, true, 20, 1, 100, 0, false), MON_EV_FAILED);
    mon_reset(&m);
    for (k = 0; k < 2000; k++) {
        CHECK(mon_report(&m, (k % 25) == 0, 20, 1, 100, 0, false) != MON_EV_FAILED);
    }
}

static void test_dtc(void)
{
    dtc_rec_t r, r2;
    uint8_t buf[DTC_REC_SIZE], ffb[DTC_FF_SIZE];
    dtc_ff_t ff = { 123, 10050, 456, -80, 1023, 7, 0x15 }, ff2;
    char s[6];
    int c;

    CHECK_EQ(dtc_code(DTC_APP1_LOW), 0x2122);
    CHECK_EQ(dtc_code(DTC_SPEED_LOST), 0xC121);
    CHECK_EQ(dtc_find(0x062F), DTC_CAL);
    CHECK_EQ(dtc_find(0x1234), -1);
    dtc_format(0xC415, s);
    CHECK(strcmp(s, "U0415") == 0);
    dtc_format(0x2138, s);
    CHECK(strcmp(s, "P2138") == 0);
    CHECK(!dtc_mil(DTC_BTO) && dtc_mil(DTC_APP_CORR));

    dtc_clear(&r);
    CHECK_EQ(r.status, 0x50);
    CHECK(dtc_fail(&r, true));
    CHECK_EQ(r.status, 0xAF);   /* TF TFTOC PDTC CDTC TFSLC WIR */
    CHECK_EQ(r.occ, 1);
    CHECK(!dtc_fail(&r, true)); /* still failed: no new occurrence */
    CHECK_EQ(r.occ, 1);
    dtc_pass(&r);
    CHECK_EQ(r.status, 0xAE);
    CHECK(dtc_fail(&r, true));
    CHECK_EQ(r.occ, 2);
    /* next cycle: failed last cycle -> pending stays, MIL stays */
    dtc_cycle_start(&r);
    CHECK_EQ(r.status, 0xEC);   /* WIR TNCTOC TFSLC CDTC PDTC */
    /* three fault-free tested cycles -> MIL off, pending cleared after the first */
    for (c = 0; c < 3; c++) {
        dtc_pass(&r);
        dtc_cycle_start(&r);
        if (c == 0) { CHECK((r.status & DTC_ST_PDTC) == 0); CHECK(r.status & DTC_ST_WIR); }
    }
    CHECK((r.status & DTC_ST_WIR) == 0);
    CHECK(r.status & DTC_ST_CDTC);
    /* untested cycle does not count */
    r2 = r;
    dtc_cycle_start(&r);
    CHECK_EQ(r.cycles, r2.cycles);
    /* aging: 40 fault-free cycles in total remove the confirmed state */
    for (c = 0; c < 40; c++) { dtc_pass(&r); dtc_cycle_start(&r); }
    CHECK((r.status & DTC_ST_CDTC) == 0);
    CHECK(r.status & DTC_ST_TFSLC);   /* history kept until clear */
    /* BTO-style event without MIL */
    dtc_clear(&r);
    dtc_fail(&r, false);
    CHECK((r.status & DTC_ST_WIR) == 0);

    /* persistence: TF is not stored, CRC detects corruption */
    dtc_clear(&r);
    dtc_fail(&r, true);
    dtc_rec_encode(3, &r, buf);
    CHECK(dtc_rec_decode(3, buf, &r2));
    CHECK_EQ(r2.status, r.status & ~DTC_ST_TF);
    CHECK(!dtc_rec_decode(4, buf, &r2));    /* record from another slot */
    buf[1] ^= 1;
    CHECK(!dtc_rec_decode(3, buf, &r2));
    r2 = r;
    r2.status &= (uint8_t)~DTC_ST_TF;
    CHECK(!dtc_persist_differs(&r, &r2));
    r2.occ++;
    CHECK(dtc_persist_differs(&r, &r2));

    dtc_ff_encode(&ff, ffb);
    CHECK(dtc_ff_decode(ffb, &ff2));
    CHECK(memcmp(&ff, &ff2, sizeof ff) == 0 || (ff2.torque_nm == -80 && ff2.raw1 == 1023 &&
          ff2.raw2 == 7 && ff2.speed_c == 10050 && ff2.state == 0x15));
    memset(ffb, 0xFF, sizeof ffb);
    CHECK(!dtc_ff_decode(ffb, &ff2));
}

/* ---- safety ---- */
static safety_in_t nominal(void)
{
    safety_in_t in;
    memset(&in, 0, sizeof in);
    in.raw1 = 300; in.raw2 = 150; in.pm1 = 250; in.pm2 = 255;
    in.e2e_good = 1; in.plaus_good = 1;
    return in;
}

static int run_until(safety_t *s, safety_in_t *in, safety_out_t *o, uint8_t state, int max)
{
    int k;
    for (k = 1; k <= max; k++) {
        safety_step(s, in, o);
        if (o->state == state) { return k; }
    }
    return -1;
}

static void test_safety(void)
{
    safety_t s;
    safety_out_t o;
    safety_in_t in = nominal();
    int k;

    safety_init(&s, false, 0, false, &o);
    safety_step(&s, &in, &o);
    CHECK_EQ(o.state, SAFETY_NORMAL);
    CHECK_EQ(o.pedal_pm, 250);          /* lower of the two tracks */
    CHECK_EQ(o.torque_max_nm, INT16_MAX);

    /* SR-01: track 1 open (0 V) -> substitute immediately, DEGRADED after 30 ms */
    in.raw1 = 0; in.pm1 = 0;
    safety_step(&s, &in, &o);
    CHECK_EQ(o.state, SAFETY_NORMAL);
    CHECK_EQ(o.pedal_pm, 255);          /* track 2 used for this sample already */
    k = run_until(&s, &in, &o, SAFETY_DEGRADED, 10);
    CHECK_EQ(k, 2);                     /* 3rd sample overall */
    CHECK(o.failed & BIT(DTC_APP1_LOW));
    CHECK(o.latched & BIT(DTC_APP1_LOW));
    CHECK_EQ(o.torque_max_nm, SAFETY_LIMP_T_NM);
    CHECK(o.cruise_inhibit);
    /* wire reconnected: stays DEGRADED (latched for the operation cycle) */
    in = nominal();
    for (k = 0; k < 200; k++) { safety_step(&s, &in, &o); }
    CHECK_EQ(o.state, SAFETY_DEGRADED);
    CHECK_EQ(o.pedal_pm, 255);          /* latched track 1 no longer used */
    /* SR-04: track 2 shorted to 5 V too -> SAFE_STOP */
    in.raw2 = 1023; in.pm2 = 1000;
    k = run_until(&s, &in, &o, SAFETY_SAFE_STOP, 10);
    CHECK_EQ(k, 3);
    CHECK(!o.pedal_valid);
    CHECK_EQ(o.pedal_pm, 0);
    CHECK_EQ(o.torque_max_nm, 0);
    in = nominal();
    for (k = 0; k < 100; k++) { safety_step(&s, &in, &o); }
    CHECK_EQ(o.state, SAFETY_SAFE_STOP); /* latched */
    safety_clear(&s);
    safety_step(&s, &in, &o);
    CHECK_EQ(o.state, SAFETY_NORMAL);

    /* SR-03: correlation, 100 ms */
    in.pm2 = 500;
    CHECK_EQ(o.pedal_pm, 250);
    k = run_until(&s, &in, &o, SAFETY_DEGRADED, 20);
    CHECK_EQ(k, 10);
    CHECK(o.failed & BIT(DTC_APP_CORR));
    CHECK_EQ(o.pedal_pm, 250);          /* lower of the two */
    safety_clear(&s);
    in = nominal();

    /* SR-05: BTO, 20 ms; released below 5 %; no state change, event only */
    in.brake = true;
    safety_step(&s, &in, &o);
    CHECK(!o.bto);
    safety_step(&s, &in, &o);
    CHECK(o.bto);
    CHECK(o.ev_fail & BIT(DTC_BTO));
    CHECK_EQ(o.pedal_pm, 0);
    CHECK_EQ(o.state, SAFETY_NORMAL);
    in.brake = false;                   /* brake released, pedal still pressed */
    safety_step(&s, &in, &o);
    CHECK(o.bto);
    CHECK_EQ(o.pedal_pm, 0);
    in.pm1 = 20; in.pm2 = 22;           /* pedal released */
    safety_step(&s, &in, &o);
    CHECK(!o.bto);
    CHECK(o.ev_pass & BIT(DTC_BTO));
    in = nominal();

    /* SR-07: speed lost -> DEGRADED immediately; recovers after 1 s + pedal released */
    in.speed_timeout = true;
    safety_step(&s, &in, &o);
    CHECK_EQ(o.state, SAFETY_DEGRADED);
    CHECK(o.ev_fail & BIT(DTC_SPEED_LOST));
    in.speed_timeout = false;
    for (k = 0; k < 99; k++) { safety_step(&s, &in, &o); }
    CHECK_EQ(o.state, SAFETY_DEGRADED);
    safety_step(&s, &in, &o);
    CHECK(o.ev_pass & BIT(DTC_SPEED_LOST));
    CHECK_EQ(o.state, SAFETY_DEGRADED); /* pedal at 25 %: no torque step allowed */
    in.pm1 = 10; in.pm2 = 12;
    safety_step(&s, &in, &o);
    CHECK_EQ(o.state, SAFETY_NORMAL);
    in = nominal();

    /* SR-08: E2E, 5 bad frames in a row; isolated errors tolerated */
    in.e2e_good = 0; in.e2e_bad = 1;
    for (k = 0; k < 4; k++) { safety_step(&s, &in, &o); }
    CHECK_EQ(o.state, SAFETY_NORMAL);
    safety_step(&s, &in, &o);
    CHECK_EQ(o.state, SAFETY_DEGRADED);
    CHECK(!o.speed_usable);
    in = nominal();
    for (k = 0; k < 100; k++) { safety_step(&s, &in, &o); }
    in.pm1 = 0; in.pm2 = 0;
    safety_step(&s, &in, &o);
    CHECK_EQ(o.state, SAFETY_NORMAL);
    CHECK(o.speed_usable);
    in = nominal();

    /* SR-11: overrun 3 ticks in a row */
    in.overrun = true;
    k = run_until(&s, &in, &o, SAFETY_DEGRADED, 10);
    CHECK_EQ(k, 3);
    CHECK(o.failed & BIT(DTC_OVERRUN));

    /* SR-10/12: boot faults */
    safety_init(&s, true, 1, false, &o);
    CHECK(o.ev_fail & BIT(DTC_WDT));
    in = nominal();
    safety_step(&s, &in, &o);
    CHECK_EQ(o.state, SAFETY_DEGRADED);
    safety_init(&s, true, 2, false, &o);
    safety_step(&s, &in, &o);
    CHECK_EQ(o.state, SAFETY_SAFE_STOP);
    safety_init(&s, false, 0, true, &o);
    safety_step(&s, &in, &o);
    CHECK_EQ(o.state, SAFETY_DEGRADED);
    CHECK(o.failed & BIT(DTC_CAL));

    /* speed plausibility */
    CHECK(safety_speed_plausible(10000, 10400, 1));
    CHECK(!safety_speed_plausible(10000, 10600, 1));
    CHECK(safety_speed_plausible(10000, 10600, 2));     /* one frame lost */
    CHECK(!safety_speed_plausible(29900, 30100, 1));    /* > 300 km/h */
}

/* ---- ISO-TP / UDS ---- */
static dtc_rec_t g_recs[DTC_COUNT];
static bool g_cleared;
static bool stub_ff(uint8_t idx, uint8_t ff[DTC_FF_SIZE])
{
    uint8_t i;
    if (idx != DTC_APP1_LOW) { return false; }
    for (i = 0; i < DTC_FF_SIZE; i++) { ff[i] = (uint8_t)(0x10 + i); }
    return true;
}
static uint8_t stub_clear(void) { g_cleared = true; return 0; }
static uint8_t stub_clear_cnc(void) { return UDS_NRC_CNC; }
static uint8_t stub_did(uint16_t did, uint8_t *out, uint8_t max, uint8_t *len)
{
    (void)max;
    if (did != 0xF189) { return UDS_NRC_ROOR; }
    memcpy(out, "0.3.0", 5);
    *len = 5;
    return 0;
}

static void test_isotp_uds(void)
{
    uds_ctx_t c = { g_recs, stub_ff, stub_clear, stub_did, 0 };
    uint8_t r[64];
    uint8_t q[8], n;
    int i;
    isotp_tx_t t;
    can_frame_t f, fc;
    uint8_t got[64];
    int gl = 0, frames = 0;

    for (i = 0; i < DTC_COUNT; i++) { dtc_clear(&g_recs[i]); }
    dtc_fail(&g_recs[DTC_APP1_LOW], true);
    dtc_fail(&g_recs[DTC_SPEED_LOST], true);
    dtc_pass(&g_recs[DTC_SPEED_LOST]);

    q[0] = 0x19; q[1] = 0x01; q[2] = 0x08;            /* count confirmed */
    n = uds_handle(&c, q, 3, r, sizeof r);
    CHECK_EQ(n, 6);
    CHECK_EQ(r[0], 0x59);
    CHECK_EQ(r[5], 2);
    q[2] = 0x01;                                       /* testFailed only */
    n = uds_handle(&c, q, 3, r, sizeof r);
    CHECK_EQ(r[5], 1);
    q[1] = 0x02; q[2] = 0x08;                          /* list confirmed */
    n = uds_handle(&c, q, 3, r, sizeof r);
    CHECK_EQ(n, 3 + 8);
    CHECK_EQ(r[3], 0x21); CHECK_EQ(r[4], 0x22); CHECK_EQ(r[5], 0x00); CHECK_EQ(r[6], 0xAF);
    CHECK_EQ(r[7], 0xC1); CHECK_EQ(r[8], 0x21); CHECK_EQ(r[10], 0xAE);
    q[1] = 0x0A;
    n = uds_handle(&c, q, 2, r, sizeof r);
    CHECK_EQ(n, 3 + 4 * DTC_COUNT);
    q[1] = 0x04; q[2] = 0x21; q[3] = 0x22; q[4] = 0x00; q[5] = 0x01;
    n = uds_handle(&c, q, 6, r, sizeof r);
    CHECK_EQ(n, 6 + 4 + DTC_FF_SIZE);
    CHECK_EQ(r[6], 0x01); CHECK_EQ(r[8], 0xDF); CHECK_EQ(r[10], 0x10);
    q[3] = 0x99;                                       /* unknown DTC */
    n = uds_handle(&c, q, 6, r, sizeof r);
    CHECK(n == 3 && r[0] == 0x7F && r[2] == UDS_NRC_ROOR);
    q[1] = 0x55;
    n = uds_handle(&c, q, 2, r, sizeof r);
    CHECK(n == 3 && r[2] == UDS_NRC_SFNS);
    q[0] = 0x14; q[1] = 0xFF; q[2] = 0xFF; q[3] = 0xFF;
    n = uds_handle(&c, q, 4, r, sizeof r);
    CHECK(n == 1 && r[0] == 0x54 && g_cleared);
    c.clear_all = stub_clear_cnc;
    n = uds_handle(&c, q, 4, r, sizeof r);
    CHECK(n == 3 && r[2] == UDS_NRC_CNC);
    q[1] = 0x00;
    n = uds_handle(&c, q, 4, r, sizeof r);
    CHECK(n == 3 && r[2] == UDS_NRC_ROOR);
    q[0] = 0x22; q[1] = 0xF1; q[2] = 0x89;
    n = uds_handle(&c, q, 3, r, sizeof r);
    CHECK(n == 8 && r[0] == 0x62 && r[3] == '0');
    q[0] = 0x3E; q[1] = 0x80;
    CHECK_EQ(uds_handle(&c, q, 2, r, sizeof r), 0);
    q[0] = 0x31;
    n = uds_handle(&c, q, 2, r, sizeof r);
    CHECK(n == 3 && r[2] == UDS_NRC_SNS);
    q[0] = 0x19;
    n = uds_handle(&c, q, 1, r, sizeof r);
    CHECK(n == 3 && r[2] == UDS_NRC_IMLOIF);

    /* ISO-TP: 51-byte response = FF + 7 CFs, BS 2, STmin 15 ms (2 ticks) */
    isotp_init(&t, 0x7E8);
    for (i = 0; i < 51; i++) { t.buf[i] = (uint8_t)i; }
    CHECK(isotp_start(&t, 51));
    CHECK(!isotp_start(&t, 5));
    CHECK(isotp_next(&t, &f));
    CHECK(f.data[0] == 0x10 && f.data[1] == 51 && f.dlc == 8);
    memcpy(got, &f.data[2], 6); gl = 6;
    isotp_sent(&t);
    CHECK(!isotp_next(&t, &f));                        /* waiting for FC */
    fc.id = 0x7E0; fc.dlc = 3; fc.data[0] = 0x30; fc.data[1] = 2; fc.data[2] = 15;
    isotp_on_fc(&t, &fc);
    for (i = 0; i < 100 && isotp_busy(&t); i++) {
        if (isotp_next(&t, &f)) {
            int nn = 51 - gl < 7 ? 51 - gl : 7;
            CHECK_EQ(f.data[0], 0x20 | ((frames + 1) & 15));
            memcpy(got + gl, &f.data[1], (size_t)nn); gl += nn;
            frames++;
            isotp_sent(&t);
        } else if (frames % 2 == 0 && frames > 0 && i % 5 == 0) {
            isotp_on_fc(&t, &fc);                      /* next block */
        }
        isotp_tick(&t);
    }
    CHECK(!isotp_busy(&t));
    CHECK_EQ(frames, 7);
    CHECK_EQ(gl, 51);
    CHECK(got[50] == 50 && got[6] == 6);
    /* FC timeout aborts */
    CHECK(isotp_start(&t, 20));
    isotp_next(&t, &f); isotp_sent(&t);
    for (i = 0; i < (int)ISOTP_FC_TIMEOUT; i++) { isotp_tick(&t); }
    CHECK(!isotp_busy(&t));
    CHECK_EQ(t.timeouts, 1);
    /* single frame */
    t.buf[0] = 0x54;
    CHECK(isotp_start(&t, 1));
    CHECK(isotp_next(&t, &f));
    CHECK(f.data[0] == 1 && f.data[1] == 0x54 && f.data[2] == 0xAA);
    isotp_sent(&t);
    CHECK(!isotp_busy(&t));
    /* SF request parsing */
    f.dlc = 8; f.data[0] = 0x03; f.data[1] = 0x19; f.data[2] = 0x02; f.data[3] = 0xFF;
    CHECK(isotp_rx_sf(&f, q, &n));
    CHECK(n == 3 && q[0] == 0x19);
    f.data[0] = 0x10;
    CHECK(!isotp_rx_sf(&f, q, &n));
    f.data[0] = 0x00;
    CHECK(!isotp_rx_sf(&f, q, &n));
}

void test_safety_all(void)
{
    test_mon();
    test_dtc();
    test_safety();
    test_isotp_uds();
}
