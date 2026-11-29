#include "msgs.h"

void msg_put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)(v >> 8);
}

uint16_t msg_get_u16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | (uint16_t)((uint16_t)p[1] << 8));
}

void msg_put_u32(uint8_t *p, uint32_t v)
{
    msg_put_u16(p, (uint16_t)(v & 0xFFFFu));
    msg_put_u16(p + 2, (uint16_t)(v >> 16));
}

static void clear(can_frame_t *f, uint16_t id)
{
    uint8_t i;
    f->id = id;
    f->dlc = 8u;
    for (i = 0u; i < 8u; i++) { f->data[i] = 0u; }
}

void msg_pack_ecu_trq(const msg_ecu_trq_t *m, can_frame_t *f)
{
    clear(f, MSG_ID_ECU_TRQ);
    msg_put_u16(&f->data[2], (uint16_t)m->torque_nm);
    msg_put_u16(&f->data[4], m->pedal_pm);
    f->data[6] = m->flags;
    f->data[7] = m->throttle_pct;
}

void msg_pack_ecu_status(const msg_ecu_status_t *m, can_frame_t *f)
{
    clear(f, MSG_ID_ECU_STATUS);
    f->data[2] = m->set_kmh;
    f->data[3] = m->ping_echo;
    f->data[4] = m->ping_dwell;
    f->data[5] = m->safety;
    f->data[6] = m->in_flags;
    f->data[7] = m->last_dtc;
}

void msg_pack_veh_speed(const msg_veh_speed_t *m, can_frame_t *f)
{
    clear(f, MSG_ID_VEH_SPEED);
    msg_put_u16(&f->data[2], m->speed_c);
    f->data[4] = m->ping;
    f->data[5] = m->flags;
}

void msg_pack_hil_driver(const msg_hil_driver_t *m, can_frame_t *f)
{
    clear(f, MSG_ID_HIL_DRIVER);
    msg_put_u16(&f->data[2], m->a);
    f->data[4] = m->bits;
    msg_put_u16(&f->data[5], m->b);
}

void msg_unpack_veh_speed(const can_frame_t *f, msg_veh_speed_t *m)
{
    m->speed_c = msg_get_u16(&f->data[2]);
    m->ping = f->data[4];
    m->flags = f->data[5];
}

void msg_unpack_hil_driver(const can_frame_t *f, msg_hil_driver_t *m)
{
    m->a = msg_get_u16(&f->data[2]);
    m->bits = f->data[4];
    m->b = msg_get_u16(&f->data[5]);
}
