#include "tinytest.h"
#include "stats.h"

void test_stats(void)
{
    stat16_t s;
    stat16_reset(&s);
    CHECK_EQ(stat16_avg(&s), 0);
    CHECK_EQ(stat16_min(&s), 0);
    stat16_add(&s, 10);
    stat16_add(&s, 20);
    stat16_add(&s, 31);
    CHECK_EQ(stat16_min(&s), 10);
    CHECK_EQ(s.max, 31);
    CHECK_EQ(stat16_avg(&s), 20);  /* 61/3 = 20.33 */
    CHECK_EQ(s.n, 3);

    CHECK_EQ(sat_u16(70000UL), 65535);
    CHECK_EQ(sat_u16(1234UL), 1234);

    /* Overflow protection keeps the average sane. */
    stat16_reset(&s);
    s.sum = 0x7FFFFFF0UL;
    s.n = 0x7FFFFFF0UL / 1000UL;
    stat16_add(&s, 1000);
    CHECK(s.sum < 0x80000000UL);
    CHECK(stat16_avg(&s) >= 999 && stat16_avg(&s) <= 1001);
}
