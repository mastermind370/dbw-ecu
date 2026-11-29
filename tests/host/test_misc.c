#include <string.h>
#include "tinytest.h"
#include "debounce.h"
#include "crc8.h"
#include "cal_record.h"

void test_debounce(void)
{
    debounce_t d;
    debounce_init(&d, 3, false);
    CHECK(!debounce_update(&d, true));
    CHECK(!debounce_update(&d, true));
    CHECK(debounce_update(&d, true));   /* 3rd consecutive sample */
    CHECK(d.changed);
    CHECK(debounce_update(&d, true));
    CHECK(!d.changed);
    /* a 2-sample glitch is rejected */
    CHECK(debounce_update(&d, false));
    CHECK(debounce_update(&d, false));
    CHECK(debounce_update(&d, true));
    CHECK(debounce_update(&d, false));
    CHECK(debounce_update(&d, false));
    CHECK(!debounce_update(&d, false));
    CHECK(d.changed);
}

void test_crc8(void)
{
    /* CRC-8/SAE-J1850 catalogue check value */
    const uint8_t check[] = "123456789";
    /* AUTOSAR SWS_CRCLibrary Crc_CalculateCRC8 examples */
    const uint8_t v1[] = { 0x00, 0x00, 0x00, 0x00 };
    const uint8_t v2[] = { 0xF2, 0x01, 0x83 };
    const uint8_t v3[] = { 0x0F, 0xAA, 0x00, 0x55 };
    const uint8_t v4[] = { 0x00, 0xFF, 0x55, 0x11 };
    const uint8_t v5[] = { 0x33, 0x22, 0x55, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF };
    const uint8_t v6[] = { 0x92, 0x6B, 0x55 };
    const uint8_t v7[] = { 0xFF, 0xFF, 0xFF, 0xFF };
    uint8_t c;

    CHECK_EQ(crc8_j1850(check, 9), 0x4B);
    CHECK_EQ(crc8_j1850(v1, 4), 0x59);
    CHECK_EQ(crc8_j1850(v2, 3), 0x37);
    CHECK_EQ(crc8_j1850(v3, 4), 0x79);
    CHECK_EQ(crc8_j1850(v4, 4), 0xB8);
    CHECK_EQ(crc8_j1850(v5, 9), 0xCB);
    CHECK_EQ(crc8_j1850(v6, 3), 0x8C);
    CHECK_EQ(crc8_j1850(v7, 4), 0x74);
    /* streaming equals one-shot */
    c = crc8_j1850_update(CRC8_J1850_INIT, check, 4);
    c = crc8_j1850_update(c, check + 4, 5);
    CHECK_EQ((uint8_t)(c ^ CRC8_J1850_XOROUT), 0x4B);
}

void test_cal_record(void)
{
    pedal_cal_t in = { { 86, 937 }, { 42, 459 } };
    pedal_cal_t out;
    uint8_t rec[CAL_REC_SIZE];
    int i, bits_detected = 0;

    cal_record_encode(&in, rec);
    CHECK_EQ(rec[0], 0x1B);
    CHECK_EQ(rec[1], 0xCA);
    CHECK_EQ(cal_record_decode(rec, &out), CAL_REC_OK);
    CHECK(memcmp(&in, &out, sizeof in) == 0);

    /* every single-bit flip is detected */
    for (i = 0; i < (int)(CAL_REC_SIZE * 8); i++) {
        uint8_t bad[CAL_REC_SIZE];
        memcpy(bad, rec, sizeof bad);
        bad[i / 8] ^= (uint8_t)(1u << (i % 8));
        if (cal_record_decode(bad, &out) != CAL_REC_OK) { bits_detected++; }
    }
    CHECK_EQ(bits_detected, CAL_REC_SIZE * 8);

    /* erased EEPROM (0xFF) */
    memset(rec, 0xFF, sizeof rec);
    CHECK_EQ(cal_record_decode(rec, &out), CAL_REC_ERR_MAGIC);
}
