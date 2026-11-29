/* e2e.h - end-to-end protection, modelled on AUTOSAR E2E Profile 1
 * (not a certified implementation):
 *   data[0]        CRC-8 SAE J1850 over (DataID low, DataID high, data[1..DLC-1])
 *   data[1] bits 0-3  alive counter 0..14 (15 is invalid), bits 4-7 free
 * The Data ID is not transmitted; using the CAN ID as Data ID means a frame
 * with a corrupted ID fails the CRC check of the message it pretends to be.
 *
 * Receiver: delta = (counter - last) mod 15
 *   0            -> REPEATED   (rejected)
 *   1            -> OK
 *   2..max_delta -> OK_LOST    (accepted, delta-1 frames counted as lost)
 *   > max_delta  -> WRONG_SEQ  (rejected, re-synchronises to this counter)
 * Timeout supervision (no valid frame for N ms) is done by the caller. */
#ifndef DBW_E2E_H
#define DBW_E2E_H

#include <stdint.h>
#include <stdbool.h>
#include "frame.h"

#ifdef __cplusplus
extern "C" {
#endif

#define E2E_COUNTER_MOD 15u

typedef enum {
    E2E_OK = 0,
    E2E_OK_LOST = 1,
    E2E_INITIAL = 2,
    E2E_REPEATED = 3,
    E2E_WRONG_SEQ = 4,
    E2E_CRC_ERR = 5,
    E2E_BAD_DLC = 6
} e2e_status_t;

typedef struct {
    uint16_t data_id;
    uint8_t  counter;
} e2e_tx_t;

typedef struct {
    uint16_t data_id;
    uint8_t  dlc;          /* expected DLC */
    uint8_t  max_delta;
    uint8_t  last;
    bool     init;
    uint32_t ok;           /* accepted frames (OK, OK_LOST, INITIAL) */
    uint16_t crc_err;
    uint16_t seq_err;      /* WRONG_SEQ + invalid counter value */
    uint16_t repeated;
    uint16_t lost;
    uint16_t bad_dlc;
} e2e_rx_t;

uint8_t e2e_crc(uint16_t data_id, const can_frame_t *f);
void e2e_tx_init(e2e_tx_t *t, uint16_t data_id);
/* Writes counter and CRC into f (f->dlc must be >= 2), then advances counter. */
void e2e_protect(e2e_tx_t *t, can_frame_t *f);

void e2e_rx_init(e2e_rx_t *r, uint16_t data_id, uint8_t dlc, uint8_t max_delta);
void e2e_rx_reset_counts(e2e_rx_t *r);
e2e_status_t e2e_check(e2e_rx_t *r, const can_frame_t *f);
bool e2e_accepted(e2e_status_t s);

#ifdef __cplusplus
}
#endif
#endif
