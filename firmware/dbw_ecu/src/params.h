/* params.h - tunable parameters (no Arduino dependency). */
#ifndef DBW_PARAMS_H
#define DBW_PARAMS_H

/* Scheduler */
#define TICK_US                10000UL  /* 10 ms base tick */

/* Pedal electrical valid ranges (10-bit ADC, 5 V ref, ~4.9 mV/count).
 * Track 1 nominal 0.42..4.58 V = ~86..937. Track 2 is ~half: ~42..460.
 * Broken wire -> 1 MOhm pull-down -> ~0 counts -> out of range. */
#define T1_RAW_MIN             40u      /* ~0.20 V */
#define T1_RAW_MAX             983u     /* ~4.80 V */
#define T2_RAW_MIN             20u      /* ~0.10 V */
#define T2_RAW_MAX             520u     /* ~2.54 V (short to 5 V = 1023) */

/* Calibration acceptance */
#define CAL_T1_MIN_SPAN        400u
#define CAL_T2_MIN_SPAN        200u
#define CAL_RATIO_MIN_PM       400u     /* span2/span1 */
#define CAL_RATIO_MAX_PM       600u
#define CAL_SAMPLES            32u      /* 32 ticks = 320 ms per point */
#define CAL_MAX_SPREAD         12u      /* counts, max-min during capture */

/* Default calibration (used until one is stored in EEPROM) */
#define CAL_DEF_T1_REST        86u
#define CAL_DEF_T1_FULL        937u
#define CAL_DEF_T2_REST        42u
#define CAL_DEF_T2_FULL        459u

#define PEDAL_DEADBAND_PM      15u      /* 1.5 % at each end */

/* Inputs */
#define DEBOUNCE_TICKS         3u       /* 30 ms */

/* Throttle servo (SG90): pulse width for closed / wide-open throttle */
#define SERVO_US_CLOSED        1000u
#define SERVO_US_WOT           2000u

/* HMI */
#define LAMP_CHECK_MS          2000UL   /* MIL on at power-up */
#define LCD_MAX_WRITES_TICK    4u       /* bounds LCD time per 10 ms tick */

/* Bus */
#define SPEED_TIMEOUT_TICKS    10u      /* 100 ms without a valid VEH_Speed */
#define HIL_TIMEOUT_TICKS      10u      /* 100 ms without a valid HIL_Driver */
#define E2E_MAX_DELTA          2u       /* tolerate 1 lost frame */
#define HIL_INJECTION          1        /* allow bench pedal/button injection */

/* EEPROM layout */
#define EE_ADDR_CAL            0u       /* 12-byte calibration record */
#define EE_ADDR_DTC_HDR        16u      /* 'D' 'T' version count crc */
#define EE_ADDR_DTC            32u      /* DTC_COUNT x 16: record(4) + freeze frame(12) */
#define EE_DTC_STRIDE          16u
#define EE_DTC_VERSION         1u

/* Safety / diagnostics */
#define STABLE_UPTIME_MS       10000UL  /* clears the consecutive-watchdog counter */
#define STANDSTILL_C           100u     /* < 1 km/h: allowed to clear DTCs / reset */

#endif
