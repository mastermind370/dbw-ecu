/* frame_vectors.c - prints wire bytes produced by the firmware's frame/E2E/msgs
 * code for fixed inputs. tests/py/test_bus_python.py checks that the Python
 * implementation (tools/link.py) produces byte-identical frames. */
#include <stdio.h>
#include "frame.h"
#include "e2e.h"
#include "msgs.h"

static void emit(const char *name, can_frame_t *f)
{
    uint8_t w[FRAME_WIRE_MAX];
    uint8_t n = frame_encode(f, w), i;
    printf("%s ", name);
    for (i = 0; i < n; i++) printf("%02X", w[i]);
    printf("\n");
}

int main(void)
{
    e2e_tx_t a, b;
    can_frame_t f;
    int k;
    msg_veh_speed_t vs = { 10000, 0x7E, 1 };
    msg_hil_driver_t hd = { 125, MSG_HF_PEDAL_OVR | MSG_HF_SET, 0 };
    msg_ecu_trq_t tq = { -80, 1000, 0x7D, 42 };
    e2e_tx_init(&a, MSG_ID_VEH_SPEED);
    e2e_tx_init(&b, MSG_ID_ECU_TRQ);
    for (k = 0; k < 17; k++) {             /* counter wraps 14 -> 0 */
        vs.speed_c = (uint16_t)(10000 + 37 * k);
        msg_pack_veh_speed(&vs, &f);
        e2e_protect(&a, &f);
        emit("veh_speed", &f);
    }
    msg_pack_ecu_trq(&tq, &f);
    e2e_protect(&b, &f);
    emit("ecu_trq", &f);
    msg_pack_hil_driver(&hd, &f);
    { e2e_tx_t c; e2e_tx_init(&c, MSG_ID_HIL_DRIVER); e2e_protect(&c, &f); }
    emit("hil_driver", &f);
    f.id = MSG_ID_DIAG_REQ; f.dlc = 1; f.data[0] = 'r';
    emit("diag", &f);
    return 0;
}
