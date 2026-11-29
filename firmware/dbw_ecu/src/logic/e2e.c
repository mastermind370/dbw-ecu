#include "e2e.h"
#include "crc8.h"

static void inc(uint16_t *c)
{
    if (*c < 0xFFFFu) { (*c)++; }
}

uint8_t e2e_crc(uint16_t data_id, const can_frame_t *f)
{
    uint8_t id[2];
    uint8_t crc;
    id[0] = (uint8_t)(data_id & 0xFFu);
    id[1] = (uint8_t)(data_id >> 8);
    crc = crc8_j1850_update(CRC8_J1850_INIT, id, 2u);
    if (f->dlc > 1u) {
        crc = crc8_j1850_update(crc, &f->data[1], (uint16_t)(f->dlc - 1u));
    }
    return (uint8_t)(crc ^ CRC8_J1850_XOROUT);
}

void e2e_tx_init(e2e_tx_t *t, uint16_t data_id)
{
    t->data_id = data_id;
    t->counter = 0u;
}

void e2e_protect(e2e_tx_t *t, can_frame_t *f)
{
    f->data[1] = (uint8_t)((f->data[1] & 0xF0u) | (t->counter & 0x0Fu));
    f->data[0] = e2e_crc(t->data_id, f);
    t->counter = (uint8_t)((t->counter + 1u) % E2E_COUNTER_MOD);
}

void e2e_rx_init(e2e_rx_t *r, uint16_t data_id, uint8_t dlc, uint8_t max_delta)
{
    r->data_id = data_id;
    r->dlc = dlc;
    r->max_delta = (max_delta == 0u) ? 1u : max_delta;
    r->init = false;
    r->last = 0u;
    e2e_rx_reset_counts(r);
}

void e2e_rx_reset_counts(e2e_rx_t *r)
{
    r->ok = 0u;
    r->crc_err = 0u;
    r->seq_err = 0u;
    r->repeated = 0u;
    r->lost = 0u;
    r->bad_dlc = 0u;
}

e2e_status_t e2e_check(e2e_rx_t *r, const can_frame_t *f)
{
    uint8_t ctr;
    uint8_t delta;
    if (f->dlc != r->dlc || f->dlc < 2u) { inc(&r->bad_dlc); return E2E_BAD_DLC; }
    if (e2e_crc(r->data_id, f) != f->data[0]) { inc(&r->crc_err); return E2E_CRC_ERR; }
    ctr = (uint8_t)(f->data[1] & 0x0Fu);
    if (ctr >= E2E_COUNTER_MOD) { inc(&r->seq_err); return E2E_WRONG_SEQ; }
    if (!r->init) {
        r->init = true;
        r->last = ctr;
        r->ok++;
        return E2E_INITIAL;
    }
    delta = (uint8_t)((ctr + E2E_COUNTER_MOD - r->last) % E2E_COUNTER_MOD);
    r->last = ctr;
    if (delta == 0u) { inc(&r->repeated); return E2E_REPEATED; }
    if (delta > r->max_delta) { inc(&r->seq_err); return E2E_WRONG_SEQ; }
    r->ok++;
    if (delta > 1u) {
        uint32_t l = (uint32_t)r->lost + (uint32_t)(delta - 1u);
        r->lost = (l > 0xFFFFu) ? (uint16_t)0xFFFFu : (uint16_t)l;
        return E2E_OK_LOST;
    }
    return E2E_OK;
}

bool e2e_accepted(e2e_status_t s)
{
    return s == E2E_OK || s == E2E_OK_LOST || s == E2E_INITIAL;
}
