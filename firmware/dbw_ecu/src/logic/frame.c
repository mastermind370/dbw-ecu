#include "frame.h"

static uint8_t put(uint8_t *out, uint8_t n, uint8_t b)
{
    if (b == FRAME_FLAG || b == FRAME_ESC) {
        out[n++] = FRAME_ESC;
        out[n++] = (uint8_t)(b ^ FRAME_ESC_XOR);
    } else {
        out[n++] = b;
    }
    return n;
}

uint8_t frame_encode(const can_frame_t *f, uint8_t *out)
{
    uint8_t n = 0u;
    uint8_t i;
    uint8_t dlc = (f->dlc > FRAME_MAX_DLC) ? FRAME_MAX_DLC : f->dlc;
    out[n++] = FRAME_FLAG;
    n = put(out, n, (uint8_t)((f->id >> 8) & 0x07u));
    n = put(out, n, (uint8_t)(f->id & 0xFFu));
    n = put(out, n, dlc);
    for (i = 0u; i < dlc; i++) {
        n = put(out, n, f->data[i]);
    }
    out[n++] = FRAME_FLAG;
    return n;
}

void frame_dec_init(frame_dec_t *d)
{
    d->len = 0u;
    d->esc = false;
    d->discard = false;
    d->err_len = 0u;
    d->err_dlc = 0u;
    d->err_esc = 0u;
}

static void inc(uint16_t *c)
{
    if (*c < 0xFFFFu) { (*c)++; }
}

bool frame_dec_byte(frame_dec_t *d, uint8_t b, can_frame_t *out)
{
    if (b == FRAME_FLAG) {
        bool ok = false;
        if (d->esc) {
            inc(&d->err_esc);
        } else if (d->discard) {
            /* error already counted */
        } else if (d->len == 0u) {
            /* idle or back-to-back flags */
        } else if (d->len < 3u) {
            inc(&d->err_len);
        } else {
            uint16_t id = (uint16_t)(((uint16_t)d->buf[0] << 8) | d->buf[1]);
            uint8_t dlc = d->buf[2];
            if (dlc > FRAME_MAX_DLC || id > 0x7FFu) {
                inc(&d->err_dlc);
            } else if (d->len != (uint8_t)(3u + dlc)) {
                inc(&d->err_len);
            } else {
                uint8_t i;
                out->id = id;
                out->dlc = dlc;
                for (i = 0u; i < FRAME_MAX_DLC; i++) {
                    out->data[i] = (i < dlc) ? d->buf[3u + i] : 0u;
                }
                ok = true;
            }
        }
        d->len = 0u;
        d->esc = false;
        d->discard = false;
        return ok;
    }
    if (d->discard) { return false; }
    if (d->esc) {
        d->esc = false;
        b = (uint8_t)(b ^ FRAME_ESC_XOR);
        if (b != FRAME_FLAG && b != FRAME_ESC) {
            inc(&d->err_esc);
            d->discard = true;
            return false;
        }
    } else if (b == FRAME_ESC) {
        d->esc = true;
        return false;
    }
    if (d->len >= FRAME_RAW_MAX) {
        inc(&d->err_len);
        d->discard = true;
        return false;
    }
    d->buf[d->len++] = b;
    return false;
}

uint16_t frame_dec_errors(const frame_dec_t *d)
{
    uint32_t s = (uint32_t)d->err_len + d->err_dlc + d->err_esc;
    return (s > 0xFFFFu) ? (uint16_t)0xFFFFu : (uint16_t)s;
}
