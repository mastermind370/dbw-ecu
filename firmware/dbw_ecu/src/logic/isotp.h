/* isotp.h - ISO 15765-2 (ISO-TP) transport, minimal (pure logic).
 * Requests: single frames only (PCI 0x0N, N <= 7) - all supported UDS
 * requests fit. Responses: single frame, or first frame + consecutive frames
 * paced by the tester's flow control (block size, STmin in ticks), with a
 * 1 s N_Bs timeout. Frames are padded to 8 bytes with 0xAA. */
#ifndef DBW_ISOTP_H
#define DBW_ISOTP_H

#include <stdint.h>
#include <stdbool.h>
#include "frame.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ISOTP_BUF       64u
#define ISOTP_PAD       0xAAu
#define ISOTP_FC_TIMEOUT 100u  /* ticks (1 s) */

typedef struct {
    uint8_t  buf[ISOTP_BUF];
    uint8_t  len, pos, sn, state;
    uint8_t  bs, bs_cnt, stmin, gap;
    uint8_t  timer;
    uint16_t tx_id;
    uint16_t timeouts;
} isotp_tx_t;

void isotp_init(isotp_tx_t *t, uint16_t tx_id);
bool isotp_busy(const isotp_tx_t *t);
/* Payload must already be in t->buf. */
bool isotp_start(isotp_tx_t *t, uint8_t len);
/* Next frame to transmit now, if any. Call isotp_sent() after it was sent. */
bool isotp_next(isotp_tx_t *t, can_frame_t *out);
void isotp_sent(isotp_tx_t *t);
void isotp_tick(isotp_tx_t *t);
void isotp_on_fc(isotp_tx_t *t, const can_frame_t *fc);
/* Extracts a single-frame request payload. */
bool isotp_rx_sf(const can_frame_t *f, uint8_t *out, uint8_t *len);

#ifdef __cplusplus
}
#endif
#endif
