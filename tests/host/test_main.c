#include "tinytest.h"

int tt_pass = 0;
int tt_fail = 0;

void test_stats(void);
void test_sched(void);
void test_pedal(void);
void test_debounce(void);
void test_crc8(void);
void test_cal_record(void);
void test_bus(void);
void test_control(void);
void test_safety_all(void);

int main(void)
{
    test_stats();
    test_sched();
    test_pedal();
    test_debounce();
    test_crc8();
    test_cal_record();
    test_bus();
    test_control();
    test_safety_all();
    printf("host unit tests: %d checks passed, %d failed\n", tt_pass, tt_fail);
    return tt_fail == 0 ? 0 : 1;
}
