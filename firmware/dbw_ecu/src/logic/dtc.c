#include "dtc.h"
#include "crc8.h"
#include "rom.h"

static const uint16_t k_codes[DTC_COUNT] ROM = {
    0x2122, 0x2123, 0x2127, 0x2128, 0x2138, 0x2299,
    0xC121, 0xC415, 0x0501, 0x0606, 0x0607, 0x062F
};

uint16_t dtc_code(uint8_t idx)
{
    return (idx < DTC_COUNT) ? ROM_RD16(&k_codes[idx]) : 0u;
}

bool dtc_mil(uint8_t idx)
{
    return idx != DTC_BTO;   /* BTO is logged as an event, no MIL */
}

int8_t dtc_find(uint16_t code)
{
    uint8_t i;
    for (i = 0u; i < DTC_COUNT; i++) {
        if (dtc_code(i) == code) { return (int8_t)i; }
    }
    return -1;
}

static char hexd(uint16_t d)
{
    return (char)((d < 10u) ? ('0' + d) : ('A' + d - 10u));
}

void dtc_format(uint16_t code, char out[6])
{
    uint8_t sys = (uint8_t)((code >> 14) & 3u);
    out[0] = (sys == 0u) ? 'P' : ((sys == 1u) ? 'C' : ((sys == 2u) ? 'B' : 'U'));
    out[1] = hexd((uint16_t)((code >> 12) & 3u));
    out[2] = hexd((uint16_t)((code >> 8) & 15u));
    out[3] = hexd((uint16_t)((code >> 4) & 15u));
    out[4] = hexd((uint16_t)(code & 15u));
    out[5] = '\0';
}

void dtc_clear(dtc_rec_t *r)
{
    r->status = DTC_ST_INIT;
    r->occ = 0u;
    r->cycles = 0u;
}

void dtc_cycle_start(dtc_rec_t *r)
{
    uint8_t st = r->status;
    uint8_t aging = (uint8_t)(r->cycles & 0x3Fu);
    uint8_t heal = (uint8_t)(r->cycles >> 6);
    bool tested = (st & DTC_ST_TNCTOC) == 0u;
    bool failed = (st & DTC_ST_TFTOC) != 0u;

    if (failed) {
        aging = 0u;
        heal = 0u;
    } else if (tested) {
        st = (uint8_t)(st & ~DTC_ST_PDTC);
        if (st & DTC_ST_WIR) {
            heal++;
            if (heal >= DTC_HEAL_CYCLES) { st = (uint8_t)(st & ~DTC_ST_WIR); heal = 0u; }
        }
        if (st & DTC_ST_CDTC) {
            aging++;
            if (aging >= DTC_AGING_CYCLES) { st = (uint8_t)(st & ~DTC_ST_CDTC); aging = 0u; }
        }
    }
    st = (uint8_t)((st & ~(DTC_ST_TF | DTC_ST_TFTOC)) | DTC_ST_TNCTOC);
    r->status = st;
    r->cycles = (uint8_t)(((uint8_t)(heal << 6)) | (uint8_t)(aging & 0x3Fu));
}

bool dtc_fail(dtc_rec_t *r, bool mil)
{
    bool fresh = (r->status & DTC_ST_TF) == 0u;
    uint8_t st = (uint8_t)(r->status | DTC_ST_TF | DTC_ST_TFTOC | DTC_ST_PDTC |
                           DTC_ST_CDTC | DTC_ST_TFSLC);
    st = (uint8_t)(st & ~(DTC_ST_TNCSLC | DTC_ST_TNCTOC));
    if (mil) { st |= DTC_ST_WIR; }
    r->status = st;
    r->cycles = 0u;
    if (fresh && r->occ < 255u) { r->occ++; }
    return fresh;
}

void dtc_pass(dtc_rec_t *r)
{
    r->status = (uint8_t)(r->status & ~(DTC_ST_TF | DTC_ST_TNCSLC | DTC_ST_TNCTOC));
}

bool dtc_persist_differs(const dtc_rec_t *a, const dtc_rec_t *b)
{
    return ((a->status ^ b->status) & (uint8_t)~DTC_ST_TF) != 0u ||
           a->occ != b->occ || a->cycles != b->cycles;
}

void dtc_rec_encode(uint8_t idx, const dtc_rec_t *r, uint8_t out[DTC_REC_SIZE])
{
    uint8_t b[4];
    b[0] = idx;
    b[1] = out[0] = (uint8_t)(r->status & ~DTC_ST_TF);
    b[2] = out[1] = r->occ;
    b[3] = out[2] = r->cycles;
    out[3] = crc8_j1850(b, 4u);
}

bool dtc_rec_decode(uint8_t idx, const uint8_t in[DTC_REC_SIZE], dtc_rec_t *r)
{
    uint8_t b[4];
    b[0] = idx; b[1] = in[0]; b[2] = in[1]; b[3] = in[2];
    if (crc8_j1850(b, 4u) != in[3]) { return false; }
    r->status = in[0];
    r->occ = in[1];
    r->cycles = in[2];
    return true;
}

void dtc_ff_encode(const dtc_ff_t *f, uint8_t out[DTC_FF_SIZE])
{
    uint32_t raws = ((uint32_t)(f->raw1 & 0x3FFu)) | ((uint32_t)(f->raw2 & 0x3FFu) << 10);
    out[0] = (uint8_t)f->uptime_s;
    out[1] = (uint8_t)(f->uptime_s >> 8);
    out[2] = (uint8_t)f->speed_c;
    out[3] = (uint8_t)(f->speed_c >> 8);
    out[4] = (uint8_t)f->pedal_pm;
    out[5] = (uint8_t)(f->pedal_pm >> 8);
    out[6] = (uint8_t)((uint16_t)f->torque_nm);
    out[7] = (uint8_t)((uint16_t)f->torque_nm >> 8);
    out[8] = (uint8_t)raws;
    out[9] = (uint8_t)(raws >> 8);
    out[10] = (uint8_t)(raws >> 16);
    out[11] = f->state;
}

static uint16_t get16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | (uint16_t)((uint16_t)p[1] << 8));
}

bool dtc_ff_decode(const uint8_t in[DTC_FF_SIZE], dtc_ff_t *f)
{
    uint8_t i, all = 0xFFu;
    uint32_t raws;
    for (i = 0u; i < DTC_FF_SIZE; i++) { all &= in[i]; }
    if (all == 0xFFu) { return false; }
    f->uptime_s = get16(&in[0]);
    f->speed_c = get16(&in[2]);
    f->pedal_pm = get16(&in[4]);
    f->torque_nm = (int16_t)get16(&in[6]);
    raws = (uint32_t)in[8] | ((uint32_t)in[9] << 8) | ((uint32_t)in[10] << 16);
    f->raw1 = (uint16_t)(raws & 0x3FFu);
    f->raw2 = (uint16_t)((raws >> 10) & 0x3FFu);
    f->state = in[11];
    return true;
}
