#include <Arduino.h>
#include "com.h"

#define RXQ_LEN 6u

typedef struct {
    can_frame_t f;
    uint32_t    t;
} rxq_entry_t;

static frame_dec_t s_dec;
static rxq_entry_t s_q[RXQ_LEN];
static uint8_t s_head, s_tail, s_count;
static can_frame_t s_tmp;
static uint16_t s_qovf, s_tx_drops, s_err_base;
static uint32_t s_tx;

void com_init(void)
{
    frame_dec_init(&s_dec);
    s_head = s_tail = s_count = 0u;
    com_reset_counts();
}

void com_poll_rx(void)
{
    while (Serial.available() > 0) {
        int b = Serial.read();
        if (b < 0) { break; }
        if (frame_dec_byte(&s_dec, (uint8_t)b, &s_tmp)) {
            if (s_count >= RXQ_LEN) {
                if (s_qovf < 0xFFFFu) { s_qovf++; }
                continue;
            }
            s_q[s_head].f = s_tmp;
            s_q[s_head].t = (uint32_t)micros();
            s_head = (uint8_t)((s_head + 1u) % RXQ_LEN);
            s_count++;
        }
    }
}

bool com_pop(can_frame_t *f, uint32_t *t_rx_us)
{
    if (s_count == 0u) { return false; }
    *f = s_q[s_tail].f;
    *t_rx_us = s_q[s_tail].t;
    s_tail = (uint8_t)((s_tail + 1u) % RXQ_LEN);
    s_count--;
    return true;
}

bool com_send(const can_frame_t *f)
{
    uint8_t buf[FRAME_WIRE_MAX];
    uint8_t n = frame_encode(f, buf);
    if (Serial.availableForWrite() < (int)n) {
        if (s_tx_drops < 0xFFFFu) { s_tx_drops++; }
        return false;
    }
    Serial.write(buf, n);
    s_tx++;
    return true;
}

void com_reset_counts(void)
{
    s_qovf = 0u;
    s_tx_drops = 0u;
    s_tx = 0u;
    s_err_base = frame_dec_errors(&s_dec);
}

uint16_t com_framing_errors(void) { return (uint16_t)(frame_dec_errors(&s_dec) - s_err_base); }
uint16_t com_queue_overflows(void) { return s_qovf; }
uint16_t com_tx_drops(void) { return s_tx_drops; }
uint32_t com_tx_frames(void) { return s_tx; }
