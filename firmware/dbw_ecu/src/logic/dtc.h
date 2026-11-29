/* dtc.h - diagnostic trouble codes: OBD-style codes, ISO 14229-1 status byte,
 * occurrence counter, aging and freeze frame (pure logic).
 *
 * Status bits (UDS DTCStatusMask):
 *   0x01 TF     testFailed (now)            0x10 TNCSLC testNotCompletedSinceLastClear
 *   0x02 TFTOC  testFailedThisOperationCycle 0x20 TFSLC  testFailedSinceLastClear
 *   0x04 PDTC   pendingDTC                  0x40 TNCTOC testNotCompletedThisOperationCycle
 *   0x08 CDTC   confirmedDTC                0x80 WIR    warningIndicatorRequested (MIL)
 * Policy: confirmed at the first qualified failure (confirmation threshold 1);
 * pending cleared after a fault-free tested operation cycle; MIL request
 * cleared after 3 consecutive fault-free cycles; confirmed DTC aged out after
 * 40 fault-free cycles. Operation cycle = power-on / reset. */
#ifndef DBW_DTC_H
#define DBW_DTC_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    DTC_APP1_LOW = 0,   /* P2122 APP sensor D (track 1) circuit low   */
    DTC_APP1_HIGH,      /* P2123 APP sensor D circuit high             */
    DTC_APP2_LOW,       /* P2127 APP sensor E (track 2) circuit low    */
    DTC_APP2_HIGH,      /* P2128 APP sensor E circuit high             */
    DTC_APP_CORR,       /* P2138 APP sensor D/E correlation            */
    DTC_BTO,            /* P2299 brake / accelerator incompatible      */
    DTC_SPEED_LOST,     /* U0121 lost communication with ABS (speed)   */
    DTC_SPEED_E2E,      /* U0415 invalid data received from ABS        */
    DTC_SPEED_PLAUS,    /* P0501 vehicle speed sensor range/performance */
    DTC_WDT,            /* P0606 control module processor (watchdog)   */
    DTC_OVERRUN,        /* P0607 control module performance (overrun)  */
    DTC_CAL,            /* P062F control module EEPROM (calibration)   */
    DTC_COUNT
};

#define DTC_ST_TF     0x01u
#define DTC_ST_TFTOC  0x02u
#define DTC_ST_PDTC   0x04u
#define DTC_ST_CDTC   0x08u
#define DTC_ST_TNCSLC 0x10u
#define DTC_ST_TFSLC  0x20u
#define DTC_ST_TNCTOC 0x40u
#define DTC_ST_WIR    0x80u
#define DTC_ST_INIT   (DTC_ST_TNCSLC | DTC_ST_TNCTOC)

#define DTC_AGING_CYCLES 40u
#define DTC_HEAL_CYCLES  3u
#define DTC_REC_SIZE     4u   /* status, occurrence, cycles, crc */
#define DTC_FF_SIZE      12u

typedef struct {
    uint8_t status;
    uint8_t occ;      /* qualified failures since clear (saturating) */
    uint8_t cycles;   /* bits 0-5 aging counter, bits 6-7 MIL heal counter */
} dtc_rec_t;

typedef struct {          /* freeze frame captured at the first occurrence */
    uint16_t uptime_s;
    uint16_t speed_c;     /* 0.01 km/h */
    uint16_t pedal_pm;
    int16_t  torque_nm;
    uint16_t raw1, raw2;  /* 10-bit ADC */
    uint8_t  state;       /* bits 0-1 safety state, 2-3 cruise state, 4 brake */
} dtc_ff_t;

uint16_t dtc_code(uint8_t idx);         /* e.g. 0x2122 for P2122, 0xC121 for U0121 */
bool     dtc_mil(uint8_t idx);          /* requests the MIL when failed */
int8_t   dtc_find(uint16_t code);       /* index or -1 */
void     dtc_format(uint16_t code, char out[6]);  /* "P2122" */

void dtc_clear(dtc_rec_t *r);
void dtc_cycle_start(dtc_rec_t *r);
bool dtc_fail(dtc_rec_t *r, bool mil);  /* true = new occurrence (TF 0 -> 1) */
void dtc_pass(dtc_rec_t *r);
/* Bytes worth persisting changed? (TF is volatile and never stored) */
bool dtc_persist_differs(const dtc_rec_t *a, const dtc_rec_t *b);

void dtc_rec_encode(uint8_t idx, const dtc_rec_t *r, uint8_t out[DTC_REC_SIZE]);
bool dtc_rec_decode(uint8_t idx, const uint8_t in[DTC_REC_SIZE], dtc_rec_t *r);
void dtc_ff_encode(const dtc_ff_t *f, uint8_t out[DTC_FF_SIZE]);
bool dtc_ff_decode(const uint8_t in[DTC_FF_SIZE], dtc_ff_t *f);   /* false if erased */

#ifdef __cplusplus
}
#endif
#endif
