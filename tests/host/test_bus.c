#include <string.h>
#include "tinytest.h"
#include "frame.h"
#include "e2e.h"
#include "msgs.h"

static int decode_all(frame_dec_t *d, const uint8_t *buf, int n, can_frame_t *out, int max)
{
    int k = 0, i;
    can_frame_t f;
    for (i = 0; i < n; i++) {
        if (frame_dec_byte(d, buf[i], &f) && k < max) { out[k++] = f; }
    }
    return k;
}

static void test_frame(void)
{
    can_frame_t f, got[4];
    frame_dec_t d;
    uint8_t w[FRAME_WIRE_MAX * 3];
    uint8_t n, n2;
    int k, i, worst = 0;

    /* round trip including bytes that need stuffing */
    f.id = 0x17E; f.dlc = 8;
    for (i = 0; i < 8; i++) { f.data[i] = (uint8_t)(0x7C + i % 3); }  /* 7C 7D 7E ... */
    n = frame_encode(&f, w);
    CHECK_EQ(w[0], FRAME_FLAG);
    CHECK_EQ(w[n - 1], FRAME_FLAG);
    for (i = 1; i < n - 1; i++) { CHECK(w[i] != FRAME_FLAG); }
    frame_dec_init(&d);
    k = decode_all(&d, w, n, got, 4);
    CHECK_EQ(k, 1);
    CHECK_EQ(got[0].id, 0x17E);
    CHECK_EQ(got[0].dlc, 8);
    CHECK(memcmp(got[0].data, f.data, 8) == 0);

    /* worst case length: every byte stuffed */
    f.id = 0x77E; f.dlc = 8;
    memset(f.data, 0x7E, 8);
    n = frame_encode(&f, w);
    worst = n;
    CHECK(worst <= (int)FRAME_WIRE_MAX);

    /* DLC 0 */
    f.id = 0x7E0; f.dlc = 0;
    n = frame_encode(&f, w);
    frame_dec_init(&d);
    CHECK_EQ(decode_all(&d, w, n, got, 4), 1);
    CHECK_EQ(got[0].dlc, 0);

    /* back-to-back frames sharing nothing; garbage before is ignored */
    f.id = 0x100; f.dlc = 2; f.data[0] = 1; f.data[1] = 2;
    w[0] = 0x55; w[1] = 0xAA;
    n = (uint8_t)(2 + frame_encode(&f, w + 2));
    n2 = frame_encode(&f, w + n);
    frame_dec_init(&d);
    k = decode_all(&d, w, n + n2, got, 4);
    CHECK_EQ(k, 2);
    CHECK_EQ(frame_dec_errors(&d), 1);  /* the 2 garbage bytes = 1 short frame */

    /* both delimiters between two frames lost -> merged -> rejected, then resync */
    n = frame_encode(&f, w);
    n2 = frame_encode(&f, w + n - 2);   /* frame 2 overwrites closing flag of frame 1 */
    memmove(w + n - 2, w + n - 1, n2 - 1); /* ... and its own opening flag is removed */
    frame_dec_init(&d);
    k = decode_all(&d, w, n - 2 + n2 - 1, got, 4);
    CHECK_EQ(k, 0);
    CHECK(frame_dec_errors(&d) >= 1);
    n = frame_encode(&f, w);
    CHECK_EQ(decode_all(&d, w, n, got, 4), 1);

    /* wrong DLC (length mismatch) */
    w[0] = FRAME_FLAG; w[1] = 0x01; w[2] = 0x00; w[3] = 5; w[4] = 1; w[5] = FRAME_FLAG;
    frame_dec_init(&d);
    CHECK_EQ(decode_all(&d, w, 6, got, 4), 0);
    CHECK_EQ(d.err_len, 1);
    /* DLC > 8 */
    w[3] = 9;
    CHECK_EQ(decode_all(&d, w, 6, got, 4), 0);
    CHECK_EQ(d.err_dlc, 1);
    /* bad escape */
    w[3] = 1; w[4] = FRAME_ESC; w[5] = 0x11; w[6] = FRAME_FLAG;
    CHECK_EQ(decode_all(&d, w, 7, got, 4), 0);
    CHECK_EQ(d.err_esc, 1);
}

static void test_e2e(void)
{
    e2e_tx_t tx;
    e2e_rx_t rx;
    can_frame_t f;
    msg_veh_speed_t m = { 10000, 7, 0 }, u;
    int i;

    e2e_tx_init(&tx, MSG_ID_VEH_SPEED);
    e2e_rx_init(&rx, MSG_ID_VEH_SPEED, 8, 2);

    msg_pack_veh_speed(&m, &f);
    e2e_protect(&tx, &f);
    CHECK_EQ(e2e_check(&rx, &f), E2E_INITIAL);
    msg_unpack_veh_speed(&f, &u);
    CHECK_EQ(u.speed_c, 10000);
    CHECK_EQ(u.ping, 7);

    /* 30 consecutive frames (wraps the 0..14 counter twice) */
    for (i = 0; i < 30; i++) {
        msg_pack_veh_speed(&m, &f);
        e2e_protect(&tx, &f);
        CHECK_EQ(e2e_check(&rx, &f), E2E_OK);
    }
    CHECK_EQ(rx.ok, 31);

    /* repeated frame */
    CHECK_EQ(e2e_check(&rx, &f), E2E_REPEATED);
    /* one lost frame is tolerated (max_delta 2) */
    msg_pack_veh_speed(&m, &f); e2e_protect(&tx, &f);
    msg_pack_veh_speed(&m, &f); e2e_protect(&tx, &f);
    CHECK_EQ(e2e_check(&rx, &f), E2E_OK_LOST);
    CHECK_EQ(rx.lost, 1);
    /* two lost frames -> wrong sequence, then resync */
    for (i = 0; i < 3; i++) { msg_pack_veh_speed(&m, &f); e2e_protect(&tx, &f); }
    CHECK_EQ(e2e_check(&rx, &f), E2E_WRONG_SEQ);
    msg_pack_veh_speed(&m, &f); e2e_protect(&tx, &f);
    CHECK_EQ(e2e_check(&rx, &f), E2E_OK);

    /* any single bit flip in the payload or counter is caught by the CRC */
    {
        int detected = 0, b;
        msg_pack_veh_speed(&m, &f); e2e_protect(&tx, &f);
        for (b = 0; b < 64; b++) {
            can_frame_t g = f;
            e2e_rx_t r2 = rx;
            g.data[b / 8] ^= (uint8_t)(1u << (b % 8));
            if (e2e_check(&r2, &g) == E2E_CRC_ERR) { detected++; }
        }
        CHECK_EQ(detected, 64);
    }
    /* right payload under the wrong ID (Data ID) fails */
    {
        e2e_rx_t r3;
        e2e_rx_init(&r3, MSG_ID_HIL_DRIVER, 8, 2);
        CHECK_EQ(e2e_check(&r3, &f), E2E_CRC_ERR);
    }
    /* wrong DLC */
    f.dlc = 7;
    CHECK_EQ(e2e_check(&rx, &f), E2E_BAD_DLC);
    /* counter value 15 is invalid even with a valid CRC */
    {
        e2e_rx_t r4;
        e2e_rx_init(&r4, MSG_ID_VEH_SPEED, 8, 2);
        msg_pack_veh_speed(&m, &f);
        f.data[1] = 0x0F;
        f.data[0] = e2e_crc(MSG_ID_VEH_SPEED, &f);
        CHECK_EQ(e2e_check(&r4, &f), E2E_WRONG_SEQ);
    }
}

static void test_msgs(void)
{
    can_frame_t f;
    msg_ecu_trq_t t = { -80, 512, 0xA6, 37 };
    msg_hil_driver_t h = { 999, MSG_HF_PEDAL_OVR | MSG_HF_SET, 511 }, h2;
    msg_pack_ecu_trq(&t, &f);
    CHECK_EQ(f.id, 0x100);
    CHECK_EQ(f.dlc, 8);
    CHECK_EQ((int16_t)msg_get_u16(&f.data[2]), -80);
    CHECK_EQ(msg_get_u16(&f.data[4]), 512);
    CHECK_EQ(f.data[6], 0xA6);
    CHECK_EQ(f.data[7], 37);
    msg_pack_hil_driver(&h, &f);
    msg_unpack_hil_driver(&f, &h2);
    CHECK_EQ(h2.a, 999);
    CHECK_EQ(h2.bits, 0x05);
    CHECK_EQ(h2.b, 511);
}

void test_bus(void)
{
    test_frame();
    test_e2e();
    test_msgs();
}
