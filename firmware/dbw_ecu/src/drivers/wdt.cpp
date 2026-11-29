#include <Arduino.h>
#include "wdt.h"
#include "../config.h"

typedef struct {
    uint16_t magic;
    uint8_t  reason;
    uint8_t  wdt_count;
    uint8_t  chk;
} resetinfo_t;

#define RI_MAGIC   0xB007u
#define RI_RUNNING 0x5Au

#if defined(__AVR__)
#include <avr/wdt.h>
#include <avr/interrupt.h>

static resetinfo_t s_ri __attribute__((section(".noinit")));
#define RI (&s_ri)

/* Runs before main(): a watchdog reset leaves WDE set with the shortest
 * time-out, so disable it before the C runtime/bootloader-independent init. */
void wdt_init3(void) __attribute__((naked, used, section(".init3")));
void wdt_init3(void)
{
    /* MCUSR = 0; then the timed sequence WDTCSR = WDCE|WDE, WDTCSR = 0.
     * Basic asm only: nothing else is safe in a naked function.
     * r1 is avr-gcc's zero register (cleared in .init2). */
    __asm__ __volatile__(
        "out 0x34, r1      \n\t"   /* MCUSR (I/O 0x34) = 0       */
        "wdr               \n\t"
        "ldi r24, 0x18     \n\t"   /* WDCE | WDE                 */
        "sts 0x60, r24     \n\t"   /* WDTCSR (mem 0x60)          */
        "sts 0x60, r1      \n\t"); /* watchdog off, within 4 cyc */
}

ISR(WDT_vect)
{
    if (s_ri.reason == RI_RUNNING) {
        s_ri.reason = RESET_WATCHDOG;
        s_ri.chk = (uint8_t)~((uint8_t)s_ri.magic ^ (uint8_t)(s_ri.magic >> 8) ^
                               s_ri.reason ^ s_ri.wdt_count);
    }
    TIMSK1 = 0;                          /* stop Servo library pulses */
    digitalWrite(PIN_SERVO, LOW);
    digitalWrite(PIN_MIL, HIGH);
    for (;;) { }                         /* hardware reset follows */
}
#else
extern "C" uint8_t *sim_noinit(void);
extern "C" void sim_wdt_start(uint16_t ms, void (*prewarn)(void));
extern "C" void sim_wdt_kick(void);
extern "C" void sim_reset_now(void);
#define RI ((resetinfo_t *)sim_noinit())

static void host_prewarn(void)
{
    if (RI->reason == RI_RUNNING) {
        RI->reason = RESET_WATCHDOG;
        RI->chk = (uint8_t)~((uint8_t)RI->magic ^ (uint8_t)(RI->magic >> 8) ^ RI->reason ^ RI->wdt_count);
    }
}
#endif

static uint8_t chk(const resetinfo_t *r)
{
    return (uint8_t)~((uint8_t)r->magic ^ (uint8_t)(r->magic >> 8) ^ r->reason ^ r->wdt_count);
}

static void store(uint8_t reason, uint8_t count)
{
    RI->magic = RI_MAGIC;
    RI->reason = reason;
    RI->wdt_count = count;
    RI->chk = chk(RI);
}

void wdt_boot(uint8_t *reason, uint8_t *wdt_count)
{
    bool valid = RI->magic == RI_MAGIC && RI->chk == chk(RI);
    uint8_t r = RESET_POWER_ON, c = 0u;
    if (valid) {
        c = RI->wdt_count;
        if (RI->reason == RESET_WATCHDOG) {
            r = RESET_WATCHDOG;
            if (c < 255u) { c++; }
        } else if (RI->reason == RESET_SOFTWARE) {
            r = RESET_SOFTWARE;
        } else {
            r = RESET_EXTERNAL;          /* reset pin / USB DTR while running */
        }
    }
    store(RI_RUNNING, c);
    *reason = r;
    *wdt_count = c;
}

void wdt_mark_stable(void)
{
    if (RI->wdt_count != 0u) { store(RI_RUNNING, 0u); }
}

#if defined(__AVR__)
void wdt_start(void)
{
    wdt_enable(WDTO_60MS);
    WDTCSR |= _BV(WDIE);                 /* interrupt first, then reset */
}

void wdt_kick(void)
{
    wdt_reset();
}

void wdt_software_reset(void)
{
    store(RESET_SOFTWARE, RI->wdt_count);
    cli();
    wdt_enable(WDTO_15MS);               /* reset-only mode */
    for (;;) { }
}

void wdt_test_hang(void)
{
    volatile uint8_t spin = 0u;
    for (;;) { spin++; }                 /* interrupts stay enabled: ISR runs */
}
#else
void wdt_start(void) { sim_wdt_start(60u, host_prewarn); }
void wdt_kick(void) { sim_wdt_kick(); }
void wdt_software_reset(void)
{
    store(RESET_SOFTWARE, RI->wdt_count);
    sim_reset_now();
}
void wdt_test_hang(void)
{
    volatile uint8_t spin = 0u;
    for (;;) { spin = (uint8_t)(spin + 1u); }
}
#endif
