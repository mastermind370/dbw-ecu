#include "tinytest.h"
#include "sched.h"

static uint32_t g_now;
static uint32_t fake_clock(void) { return g_now; }

static int runs_a, runs_b, runs_c;
static uint32_t cost_a = 100, cost_b = 50, cost_c = 0;
static uint32_t last_c_tick_time;

static void task_a(void) { runs_a++; g_now += cost_a; }
static void task_b(void) { runs_b++; g_now += cost_b; }
static void task_c(void) { runs_c++; last_c_tick_time = g_now; g_now += cost_c; }

static sched_task_t tasks[3];

static void setup_tasks(void)
{
    sched_task_t a = { "a", task_a, 1, 0, 120, 0, 0, {0, 0, 0, 0} };
    sched_task_t b = { "b", task_b, 10, 3, 0, 0, 0, {0, 0, 0, 0} };
    sched_task_t c = { "c", task_c, 50, 9, 0, 0, 0, {0, 0, 0, 0} };
    tasks[0] = a; tasks[1] = b; tasks[2] = c;
    runs_a = runs_b = runs_c = 0;
    cost_a = 100; cost_b = 50; cost_c = 0;
}

/* Advance fake time in small steps, polling like loop() would. */
static void run_for(sched_t *s, uint32_t us, uint32_t step)
{
    uint32_t end = g_now + us;
    while ((int32_t)(g_now - end) <= 0) {
        if (!sched_poll(s)) { g_now += step; }
    }
}

void test_sched(void)
{
    sched_t s;

    /* invalid tables are rejected */
    setup_tasks();
    tasks[1].offset_ticks = 10;
    CHECK(!sched_init(&s, tasks, 3, 10000, fake_clock));
    setup_tasks();
    tasks[0].period_ticks = 0;
    CHECK(!sched_init(&s, tasks, 3, 10000, fake_clock));

    /* rates and offsets over exactly 100 ticks (1 s) */
    setup_tasks();
    g_now = 5000;
    CHECK(sched_init(&s, tasks, 3, 10000, fake_clock));
    sched_start(&s);
    CHECK(!sched_poll(&s));          /* not yet released */
    run_for(&s, 1000000, 1);          /* 1 s, poll every 1 us */
    CHECK_EQ(s.ticks, 100);
    CHECK_EQ(runs_a, 100);
    CHECK_EQ(runs_b, 10);
    CHECK_EQ(runs_c, 2);
    CHECK_EQ(s.late.max, 0);           /* polled every 1 us, ideal clock */
    CHECK_EQ(stat16_min(&s.period), 10000);
    CHECK_EQ(s.period.max, 10000);
    CHECK_EQ(tasks[0].exec.max, 100);
    CHECK_EQ(stat16_avg(&tasks[0].exec), 100);
    CHECK_EQ(tasks[0].budget_viol, 0);
    CHECK_EQ(s.busy.max, 150);         /* a + b in the same tick */
    CHECK_EQ(s.missed, 0);
    CHECK_EQ(s.overruns, 0);
    /* task c (offset 9) first ran at tick index 9 -> release 10 ticks after start */
    CHECK_EQ(last_c_tick_time, 5000u + 10000u * 60u + 100u);  /* tick 59, after task a */

    /* lateness measured with coarse polling (37 us steps) */
    setup_tasks();
    g_now = 0;
    sched_init(&s, tasks, 3, 10000, fake_clock);
    sched_start(&s);
    run_for(&s, 500000, 37);
    CHECK(s.late.max > 0 && s.late.max < 37 + 150);
    CHECK(s.period.max - stat16_min(&s.period) < 37 + 150 + 37);

    /* budget violation */
    setup_tasks();
    cost_a = 200;
    g_now = 0;
    sched_init(&s, tasks, 3, 10000, fake_clock);
    sched_start(&s);
    run_for(&s, 100000, 1);
    CHECK_EQ(tasks[0].budget_viol, 10);
    CHECK_EQ(tasks[0].exec.max, 200);

    /* overrun: a tick that takes 35 ms -> overrun + 2 missed releases */
    setup_tasks();
    g_now = 0;
    sched_init(&s, tasks, 3, 10000, fake_clock);
    sched_start(&s);
    run_for(&s, 50000, 1);
    g_now = s.next_release;
    cost_a = 35000;                   /* 3.5 periods */
    CHECK(sched_poll(&s));
    cost_a = 100;
    run_for(&s, 50000, 1);
    CHECK_EQ(s.overruns, 1);
    CHECK_EQ(s.missed, 2);
    CHECK(s.period.max >= 35000);

    /* reset request clears statistics at the next tick */
    sched_request_reset(&s);
    run_for(&s, 100000, 1);
    CHECK_EQ(s.overruns, 0);
    CHECK_EQ(s.missed, 0);
    CHECK(s.ticks >= 10 && s.ticks <= 11);

    /* micros() wrap-around (every ~71.6 min on the UNO) */
    setup_tasks();
    g_now = 0xFFFFFFFFUL - 55000UL;
    sched_init(&s, tasks, 3, 10000, fake_clock);
    sched_start(&s);
    run_for(&s, 200000, 3);
    CHECK_EQ(s.ticks, 20);
    CHECK_EQ(s.missed, 0);
    CHECK(s.period.max <= 10003);
    CHECK(stat16_min(&s.period) >= 9997);
}
