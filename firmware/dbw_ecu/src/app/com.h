/* com.h - frame transport over USB serial.
 * RX: com_poll_rx() runs in the idle loop between ticks and decodes every
 *     received byte immediately (the UNO's UART RX buffer is only 64 bytes),
 *     queueing complete frames with their arrival time (micros).
 * TX: com_send() queues a frame only if it fits in the UART TX buffer, so a
 *     task never blocks on Serial; frames that don't fit are counted. */
#ifndef DBW_COM_H
#define DBW_COM_H

#include <stdint.h>
#include "../logic/frame.h"

void     com_init(void);
void     com_poll_rx(void);
bool     com_pop(can_frame_t *f, uint32_t *t_rx_us);
bool     com_send(const can_frame_t *f);
void     com_reset_counts(void);
uint16_t com_framing_errors(void);
uint16_t com_queue_overflows(void);
uint16_t com_tx_drops(void);
uint32_t com_tx_frames(void);

#endif
