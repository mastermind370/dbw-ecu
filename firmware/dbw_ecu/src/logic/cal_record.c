#include "cal_record.h"
#include "crc8.h"

static void put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)(v >> 8);
}

static uint16_t get16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | (uint16_t)((uint16_t)p[1] << 8));
}

void cal_record_encode(const pedal_cal_t *cal, uint8_t out[CAL_REC_SIZE])
{
    put16(&out[0], CAL_REC_MAGIC);
    out[2] = CAL_REC_VERSION;
    put16(&out[3], cal->t1.rest);
    put16(&out[5], cal->t1.full);
    put16(&out[7], cal->t2.rest);
    put16(&out[9], cal->t2.full);
    out[11] = crc8_j1850(out, (uint16_t)(CAL_REC_SIZE - 1u));
}

cal_rec_status_t cal_record_decode(const uint8_t in[CAL_REC_SIZE], pedal_cal_t *cal)
{
    if (get16(&in[0]) != CAL_REC_MAGIC) { return CAL_REC_ERR_MAGIC; }
    if (in[2] != CAL_REC_VERSION) { return CAL_REC_ERR_VERSION; }
    if (crc8_j1850(in, (uint16_t)(CAL_REC_SIZE - 1u)) != in[11]) { return CAL_REC_ERR_CRC; }
    cal->t1.rest = get16(&in[3]);
    cal->t1.full = get16(&in[5]);
    cal->t2.rest = get16(&in[7]);
    cal->t2.full = get16(&in[9]);
    return CAL_REC_OK;
}
