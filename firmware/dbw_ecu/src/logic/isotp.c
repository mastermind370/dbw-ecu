#include "isotp.h"

enum { ST_IDLE = 0, ST_SEND_FIRST, ST_WAIT_FC, ST_SEND_CF };

void isotp_init(isotp_tx_t *t, uint16_t tx_id)
{
    t->state = ST_IDLE;
    t->len = t->pos = t->sn = 0u;
    t->bs = t->bs_cnt = t->stmin = t->gap = t->timer = 0u;
    t->tx_id = tx_id;
    t->timeouts = 0u;
}

bool isotp_busy(const isotp_tx_t *t)
{
    return t->state != ST_IDLE;
}

bool isotp_start(isotp_tx_t *t, uint8_t len)
{
    if (t->state != ST_IDLE || len == 0u || len > ISOTP_BUF) { return false; }
    t->len = len;
    t->pos = 0u;
    t->sn = 1u;
    t->state = ST_SEND_FIRST;
    return true;
}

static void pad(can_frame_t *f, uint8_t from)
{
    uint8_t i;
    for (i = from; i < 8u; i++) { f->data[i] = ISOTP_PAD; }
    f->dlc = 8u;
}

bool isotp_next(isotp_tx_t *t, can_frame_t *out)
{
    uint8_t i, n;
    out->id = t->tx_id;
    if (t->state == ST_SEND_FIRST) {
        if (t->len <= 7u) {
            out->data[0] = t->len;
            for (i = 0u; i < t->len; i++) { out->data[1u + i] = t->buf[i]; }
            pad(out, (uint8_t)(1u + t->len));
        } else {
            out->data[0] = 0x10u;            /* FF, length < 256 */
            out->data[1] = t->len;
            for (i = 0u; i < 6u; i++) { out->data[2u + i] = t->buf[i]; }
            pad(out, 8u);
        }
        return true;
    }
    if (t->state == ST_SEND_CF && t->gap == 0u) {
        n = (uint8_t)(t->len - t->pos);
        if (n > 7u) { n = 7u; }
        out->data[0] = (uint8_t)(0x20u | (t->sn & 0x0Fu));
        for (i = 0u; i < n; i++) { out->data[1u + i] = t->buf[t->pos + i]; }
        pad(out, (uint8_t)(1u + n));
        return true;
    }
    return false;
}

void isotp_sent(isotp_tx_t *t)
{
    if (t->state == ST_SEND_FIRST) {
        if (t->len <= 7u) {
            t->state = ST_IDLE;
        } else {
            t->pos = 6u;
            t->state = ST_WAIT_FC;
            t->timer = 0u;
        }
    } else if (t->state == ST_SEND_CF) {
        uint8_t n = (uint8_t)(t->len - t->pos);
        t->pos = (uint8_t)(t->pos + ((n > 7u) ? 7u : n));
        t->sn = (uint8_t)((t->sn + 1u) & 0x0Fu);
        if (t->pos >= t->len) {
            t->state = ST_IDLE;
            return;
        }
        t->gap = t->stmin;
        if (t->bs != 0u) {
            t->bs_cnt++;
            if (t->bs_cnt >= t->bs) {
                t->state = ST_WAIT_FC;
                t->timer = 0u;
            }
        }
    }
}

void isotp_tick(isotp_tx_t *t)
{
    if (t->state == ST_WAIT_FC) {
        t->timer++;
        if (t->timer >= ISOTP_FC_TIMEOUT) {
            t->state = ST_IDLE;          /* N_Bs timeout: abort */
            if (t->timeouts < 0xFFFFu) { t->timeouts++; }
        }
    } else if (t->state == ST_SEND_CF && t->gap > 0u) {
        t->gap--;
    }
}

void isotp_on_fc(isotp_tx_t *t, const can_frame_t *fc)
{
    uint8_t fs, st;
    if (t->state != ST_WAIT_FC || fc->dlc < 3u || (fc->data[0] & 0xF0u) != 0x30u) { return; }
    fs = (uint8_t)(fc->data[0] & 0x0Fu);
    if (fs == 0u) {                      /* continue to send */
        t->bs = fc->data[1];
        t->bs_cnt = 0u;
        st = fc->data[2];
        /* STmin in ms (0..127) -> whole ticks, rounded up; us values -> 0 */
        t->stmin = (st <= 127u) ? (uint8_t)((st + 9u) / 10u) : 0u;
        t->gap = 0u;
        t->state = ST_SEND_CF;
    } else if (fs == 1u) {               /* wait */
        t->timer = 0u;
    } else {                             /* overflow / invalid */
        t->state = ST_IDLE;
    }
}

bool isotp_rx_sf(const can_frame_t *f, uint8_t *out, uint8_t *len)
{
    uint8_t n, i;
    if (f->dlc < 2u || (f->data[0] & 0xF0u) != 0x00u) { return false; }
    n = (uint8_t)(f->data[0] & 0x0Fu);
    if (n == 0u || n > 7u || n > (uint8_t)(f->dlc - 1u)) { return false; }
    for (i = 0u; i < n; i++) { out[i] = f->data[1u + i]; }
    *len = n;
    return true;
}
