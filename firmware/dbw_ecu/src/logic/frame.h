/* frame.h - CAN-style frames over UART (pure logic).
 *
 * Logical frame: ID (11-bit, sent as 2 bytes big endian), DLC (0..8), data.
 * Wire format (HDLC-style byte stuffing, RFC 1662):
 *   0x7E | stuffed(ID_H ID_L DLC D0..Dn-1) | 0x7E
 *   0x7E -> 0x7D 0x5E, 0x7D -> 0x7D 0x5D inside the frame.
 * 0x7E only ever appears as a delimiter, so the receiver re-synchronises at
 * the next delimiter after any corruption. A frame is accepted only if its
 * byte count is exactly 3 + DLC. Integrity of the payload is protected
 * end-to-end by e2e.h (CRC-8 + alive counter), not by this layer. */
#ifndef DBW_FRAME_H
#define DBW_FRAME_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FRAME_FLAG      0x7Eu
#define FRAME_ESC       0x7Du
#define FRAME_ESC_XOR   0x20u
#define FRAME_MAX_DLC   8u
#define FRAME_RAW_MAX   (3u + FRAME_MAX_DLC)
#define FRAME_WIRE_MAX  (2u + 2u * FRAME_RAW_MAX)   /* 24 bytes worst case */

typedef struct {
    uint16_t id;
    uint8_t  dlc;
    uint8_t  data[FRAME_MAX_DLC];
} can_frame_t;

typedef struct {
    uint8_t  buf[FRAME_RAW_MAX];
    uint8_t  len;
    bool     esc;
    bool     discard;      /* overlong/bad escape: skip until next flag */
    uint16_t err_len;      /* byte count != 3 + DLC, or too long */
    uint16_t err_dlc;      /* DLC > 8 or ID > 0x7FF */
    uint16_t err_esc;      /* invalid escape sequence */
} frame_dec_t;

/* Returns the number of wire bytes written to out (>= FRAME_WIRE_MAX bytes). */
uint8_t frame_encode(const can_frame_t *f, uint8_t *out);

void frame_dec_init(frame_dec_t *d);
/* Feeds one byte. Returns true when `out` holds a newly completed frame. */
bool frame_dec_byte(frame_dec_t *d, uint8_t b, can_frame_t *out);
uint16_t frame_dec_errors(const frame_dec_t *d);

#ifdef __cplusplus
}
#endif
#endif
