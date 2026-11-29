#include "tinytest.h"
#include "pedal.h"

static const pedal_limits_t lim = { 40, 983, 20, 520, 400, 200, 400, 600 };

void test_pedal(void)
{
    pedal_track_cal_t t1 = { 86, 937 };
    pedal_track_cal_t inv = { 937, 86 };
    pedal_track_cal_t zero = { 500, 500 };
    pedal_cal_t c;
    pedal_capture_t cap;
    uint16_t a1, a2;
    int i;

    CHECK(pedal_raw_in_range(40, 40, 983));
    CHECK(pedal_raw_in_range(983, 40, 983));
    CHECK(!pedal_raw_in_range(39, 40, 983));
    CHECK(!pedal_raw_in_range(0, 40, 983));       /* broken wire */
    CHECK(!pedal_raw_in_range(1023, 20, 520));    /* short to 5 V */

    /* linear map without deadband */
    CHECK_EQ(pedal_raw_to_pm(86, &t1, 0), 0);
    CHECK_EQ(pedal_raw_to_pm(937, &t1, 0), 1000);
    CHECK_EQ(pedal_raw_to_pm(511, &t1, 0), 499);  /* (425*1000)/851 = 499.4 */
    CHECK_EQ(pedal_raw_to_pm(10, &t1, 0), 0);     /* clamp low */
    CHECK_EQ(pedal_raw_to_pm(1023, &t1, 0), 1000);/* clamp high */
    /* inverted direction */
    CHECK_EQ(pedal_raw_to_pm(937, &inv, 0), 0);
    CHECK_EQ(pedal_raw_to_pm(86, &inv, 0), 1000);
    CHECK_EQ(pedal_raw_to_pm(511, &inv, 0), 500);
    /* zero span is safe */
    CHECK_EQ(pedal_raw_to_pm(700, &zero, 0), 0);
    /* deadband 15 permille */
    CHECK_EQ(pedal_raw_to_pm(90, &t1, 15), 0);    /* 4.7 pm -> 0 */
    CHECK_EQ(pedal_raw_to_pm(935, &t1, 15), 1000);
    CHECK_EQ(pedal_raw_to_pm(511, &t1, 15), 498); /* (499-15)*1000/970 = 498.97, truncated */
    /* monotonic over the full ADC range */
    {
        uint16_t prev = 0, r;
        int mono = 1;
        for (r = 0; r <= 1023; r++) {
            uint16_t v = pedal_raw_to_pm(r, &t1, 15);
            if (v < prev || v > 1000) { mono = 0; }
            prev = v;
        }
        CHECK(mono);
    }

    /* inverse map: injected pedal -> raw -> pedal within 2 permille, both directions */
    {
        int ok = 1;
        uint16_t pm;
        pedal_track_cal_t t2 = { 42, 459 };
        for (pm = 0; pm <= 1000; pm++) {
            int a = pedal_raw_to_pm(pedal_pm_to_raw(pm, &t1, 15), &t1, 15) - pm;
            int b = pedal_raw_to_pm(pedal_pm_to_raw(pm, &inv, 15), &inv, 15) - pm;
            int c = pedal_raw_to_pm(pedal_pm_to_raw(pm, &t2, 15), &t2, 15) - pm;
            if (a < -2 || a > 2 || b < -2 || b > 2 || c < -3 || c > 3) { ok = 0; }
        }
        CHECK(ok);
        CHECK_EQ(pedal_pm_to_raw(0, &t1, 15), 86);
        CHECK_EQ(pedal_pm_to_raw(1000, &t1, 15), 937);
    }

    /* calibration validation */
    c.t1.rest = 86; c.t1.full = 937; c.t2.rest = 42; c.t2.full = 459;
    CHECK_EQ(pedal_cal_validate(&c, &lim), PEDAL_CAL_OK);
    c.t1.rest = 30;
    CHECK_EQ(pedal_cal_validate(&c, &lim), PEDAL_CAL_ERR_RANGE_T1);
    c.t1.rest = 86; c.t2.full = 600;
    CHECK_EQ(pedal_cal_validate(&c, &lim), PEDAL_CAL_ERR_RANGE_T2);
    c.t2.full = 459; c.t1.full = 400;
    CHECK_EQ(pedal_cal_validate(&c, &lim), PEDAL_CAL_ERR_SPAN_T1);
    c.t1.full = 937; c.t2.full = 200;
    CHECK_EQ(pedal_cal_validate(&c, &lim), PEDAL_CAL_ERR_SPAN_T2);
    c.t2.rest = 459; c.t2.full = 42;              /* opposite direction */
    CHECK_EQ(pedal_cal_validate(&c, &lim), PEDAL_CAL_ERR_DIR);
    c.t2.rest = 42; c.t2.full = 500;              /* ratio 538 ok */
    CHECK_EQ(pedal_cal_validate(&c, &lim), PEDAL_CAL_OK);
    c.t1.rest = 100; c.t1.full = 900;             /* span 800, t2 span 458 -> 572 ok */
    CHECK_EQ(pedal_cal_validate(&c, &lim), PEDAL_CAL_OK);
    c.t2.rest = 30; c.t2.full = 520;              /* 490/800 = 612 -> ratio error */
    CHECK_EQ(pedal_cal_validate(&c, &lim), PEDAL_CAL_ERR_RATIO);
    /* inverted but consistent */
    c.t1.rest = 937; c.t1.full = 86; c.t2.rest = 459; c.t2.full = 42;
    CHECK_EQ(pedal_cal_validate(&c, &lim), PEDAL_CAL_OK);

    /* capture: stable */
    pedal_capture_start(&cap, 32);
    for (i = 0; i < 31; i++) { CHECK(!pedal_capture_add(&cap, (uint16_t)(100 + i % 3), (uint16_t)(50 + i % 2))); }
    CHECK(pedal_capture_add(&cap, 101, 50));
    CHECK(pedal_capture_add(&cap, 999, 999));     /* ignored once full */
    CHECK(pedal_capture_result(&cap, 12, &a1, &a2));
    CHECK_EQ(a1, 101);
    CHECK_EQ(a2, 50);
    /* capture: unstable (pedal moving) */
    pedal_capture_start(&cap, 32);
    for (i = 0; i < 32; i++) { pedal_capture_add(&cap, (uint16_t)(100 + 5 * i), 50); }
    CHECK(!pedal_capture_result(&cap, 12, &a1, &a2));
}
