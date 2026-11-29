/* wdt.h - hardware watchdog + reset-cause breadcrumb.
 *
 * Mode: "interrupt and system reset", 60 ms. If the scheduler stops kicking:
 *   t = 60 ms   pre-warning ISR: records RESET_WATCHDOG in .noinit RAM and
 *               forces the outputs safe (servo pulses stopped, MIL on)
 *   t = 120 ms  hardware reset (hardware clears WDIE at the first time-out,
 *               so the reset also happens if interrupts are disabled)
 * The UNO bootloader (Optiboot) clears MCUSR before the application runs,
 * so the reset cause is carried in .noinit RAM (survives resets, random at
 * power-on -> protected by magic + checksum). */
#ifndef DBW_WDT_H
#define DBW_WDT_H

#include <stdint.h>

enum { RESET_POWER_ON = 0, RESET_EXTERNAL = 1, RESET_WATCHDOG = 2, RESET_SOFTWARE = 3 };

/* Call first thing in setup(): returns the cause of this start and the number
 * of consecutive watchdog resets (cleared by wdt_mark_stable()). */
void wdt_boot(uint8_t *reason, uint8_t *wdt_count);
void wdt_start(void);
void wdt_kick(void);
void wdt_mark_stable(void);
void wdt_software_reset(void);   /* UDS 0x11: reset via the watchdog, no return */
void wdt_test_hang(void);        /* test hook: stop kicking forever, no return */

#endif
