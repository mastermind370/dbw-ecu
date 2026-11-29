#include "uds.h"

static uint8_t nrc(uint8_t *r, uint8_t sid, uint8_t code)
{
    r[0] = 0x7Fu;
    r[1] = sid;
    r[2] = code;
    return 3u;
}

static uint8_t put_dtc(uint8_t *r, uint8_t pos, uint8_t idx, uint8_t status)
{
    uint16_t code = dtc_code(idx);
    r[pos] = (uint8_t)(code >> 8);
    r[pos + 1u] = (uint8_t)code;
    r[pos + 2u] = 0x00u;          /* failure type byte */
    r[pos + 3u] = status;
    return (uint8_t)(pos + 4u);
}

static uint8_t rdtci(const uds_ctx_t *c, const uint8_t *q, uint8_t n, uint8_t *r, uint8_t max)
{
    uint8_t sub, i, pos;
    if (n < 2u) { return nrc(r, 0x19u, UDS_NRC_IMLOIF); }
    sub = q[1];
    r[0] = 0x59u;
    r[1] = sub;
    switch (sub) {
    case 0x01: {
        uint16_t cnt = 0u;
        if (n != 3u) { return nrc(r, 0x19u, UDS_NRC_IMLOIF); }
        for (i = 0u; i < DTC_COUNT; i++) { if (c->recs[i].status & q[2]) { cnt++; } }
        r[2] = UDS_STATUS_AVAIL;
        r[3] = 0x00u;             /* DTCFormatIdentifier: SAE J2012-DA (OBD) */
        r[4] = (uint8_t)(cnt >> 8);
        r[5] = (uint8_t)cnt;
        return 6u;
    }
    case 0x02:
    case 0x0A:
        if ((sub == 0x02u && n != 3u) || (sub == 0x0Au && n != 2u)) {
            return nrc(r, 0x19u, UDS_NRC_IMLOIF);
        }
        r[2] = UDS_STATUS_AVAIL;
        pos = 3u;
        for (i = 0u; i < DTC_COUNT; i++) {
            if (sub == 0x0Au || (c->recs[i].status & q[2])) {
                if ((uint8_t)(pos + 4u) > max) { break; }
                pos = put_dtc(r, pos, i, c->recs[i].status);
            }
        }
        return pos;
    case 0x04: {
        int8_t idx;
        uint8_t ff[DTC_FF_SIZE];
        if (n != 6u) { return nrc(r, 0x19u, UDS_NRC_IMLOIF); }
        idx = dtc_find((uint16_t)(((uint16_t)q[2] << 8) | q[3]));
        if (idx < 0 || q[4] != 0x00u || (q[5] != 0x01u && q[5] != 0xFFu)) {
            return nrc(r, 0x19u, UDS_NRC_ROOR);
        }
        pos = put_dtc(r, 2u, (uint8_t)idx, c->recs[(uint8_t)idx].status);
        if (c->read_ff && c->read_ff((uint8_t)idx, ff) &&
            (uint8_t)(pos + 4u + DTC_FF_SIZE) <= max) {
            r[pos++] = 0x01u;                      /* record number */
            r[pos++] = 0x01u;                      /* number of identifiers */
            r[pos++] = (uint8_t)(UDS_FF_DID >> 8);
            r[pos++] = (uint8_t)UDS_FF_DID;
            for (i = 0u; i < DTC_FF_SIZE; i++) { r[pos++] = ff[i]; }
        }
        return pos;
    }
    default:
        return nrc(r, 0x19u, UDS_NRC_SFNS);
    }
}

uint8_t uds_handle(const uds_ctx_t *c, const uint8_t *q, uint8_t n, uint8_t *r, uint8_t max)
{
    uint8_t e, len;
    if (n == 0u || max < 8u) { return 0u; }
    switch (q[0]) {
    case 0x19:
        return rdtci(c, q, n, r, max);
    case 0x14:
        if (n != 4u) { return nrc(r, 0x14u, UDS_NRC_IMLOIF); }
        if (q[1] != 0xFFu || q[2] != 0xFFu || q[3] != 0xFFu) { return nrc(r, 0x14u, UDS_NRC_ROOR); }
        e = c->clear_all ? c->clear_all() : UDS_NRC_CNC;
        if (e) { return nrc(r, 0x14u, e); }
        r[0] = 0x54u;
        return 1u;
    case 0x22: {
        uint16_t did;
        if (n != 3u) { return nrc(r, 0x22u, UDS_NRC_IMLOIF); }
        did = (uint16_t)(((uint16_t)q[1] << 8) | q[2]);
        len = 0u;
        e = c->read_did ? c->read_did(did, &r[3], (uint8_t)(max - 3u), &len) : UDS_NRC_ROOR;
        if (e) { return nrc(r, 0x22u, e); }
        r[0] = 0x62u;
        r[1] = q[1];
        r[2] = q[2];
        return (uint8_t)(3u + len);
    }
    case 0x11:
        if (n != 2u) { return nrc(r, 0x11u, UDS_NRC_IMLOIF); }
        if ((q[1] & 0x7Fu) != 0x01u) { return nrc(r, 0x11u, UDS_NRC_SFNS); }
        e = c->ecu_reset ? c->ecu_reset(0x01u) : UDS_NRC_CNC;
        if (e) { return nrc(r, 0x11u, e); }
        r[0] = 0x51u;
        r[1] = 0x01u;
        return 2u;
    case 0x3E:
        if (n != 2u) { return nrc(r, 0x3Eu, UDS_NRC_IMLOIF); }
        if ((q[1] & 0x7Fu) != 0x00u) { return nrc(r, 0x3Eu, UDS_NRC_SFNS); }
        if (q[1] & 0x80u) { return 0u; }  /* suppressPosRspMsgIndicationBit */
        r[0] = 0x7Eu;
        r[1] = 0x00u;
        return 2u;
    default:
        return nrc(r, q[0], UDS_NRC_SNS);
    }
}
