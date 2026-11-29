/* msgs.h - message catalogue ("DBC") and pack/unpack (pure logic).
 * All multi-byte signals little endian. D0 = E2E CRC, D1[3:0] = alive counter
 * for E2E-protected messages. Mirrored in tools/messages.py.
 *
 * 0x100 ECU_TrqReq   ECU->car 100 Hz  D2-3 torque request int16 [Nm at wheels]
 *                                     D4-5 pedal position u16 [permille]
 *                                     D6 flags (see MSG_TF_*), D7 throttle u8 [%]
 * 0x101 ECU_Status   ECU->car 100 Hz  D2 cruise set speed u8 [km/h, 0 = none]
 *                                     D3 ping echo, D4 ping dwell u8 [0.1 ms]
 *                                     D5 safety byte (MSG_SB_*)
 *                                     D6 input flags (MSG_SF_*), D7 last DTC index + 1 (0 = none)
 * 0x200 VEH_Speed    car->ECU 100 Hz  D2-3 vehicle speed u16 [0.01 km/h]
 *                                     D4 ping, D5 car flags, D6-7 reserved
 * 0x210 HIL_Driver   bench->ECU 100Hz D2-3 value A, D4 bits (MSG_HF_*), D5-6 value B
 *                                     PEDAL_OVR: A = pedal [permille]
 *                                     RAW_OVR:   A = raw track 1, B = raw track 2 [ADC]
 * 0x7E0 DIAG_Req     tester->ECU      D0 service/command, D1.. args (no E2E)
 * 0x7E8 DIAG_Resp    ECU->tester      D0 command, D1 status, D2.. payload
 * 0x7F0 DBG_Stats    ECU->tester 50Hz D0 mux, D1..7 (see app.cpp)
 * 0x7F1 DBG_Pedal    ECU->tester 10Hz D0-1 raw1, D2-3 raw2, D4-5 pm1, D6-7 pm2
 */
#ifndef DBW_MSGS_H
#define DBW_MSGS_H

#include <stdint.h>
#include <stdbool.h>
#include "frame.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MSG_ID_ECU_TRQ    0x100u
#define MSG_ID_ECU_STATUS 0x101u
#define MSG_ID_VEH_SPEED  0x200u
#define MSG_ID_HIL_DRIVER 0x210u
#define MSG_ID_DIAG_REQ   0x7E0u
#define MSG_ID_DIAG_RESP  0x7E8u
#define MSG_ID_DBG_STATS  0x7F0u
#define MSG_ID_DBG_PEDAL  0x7F1u

/* ECU_TrqReq flags */
#define MSG_TF_CRUISE_MASK  0x03u  /* 0 OFF, 1 STANDBY, 2 ACTIVE, 3 OVERRIDE */
#define MSG_TF_BRAKE        0x04u
#define MSG_TF_PEDAL_FAULT  0x08u
#define MSG_TF_SPEED_INVAL  0x10u
#define MSG_TF_PEDAL_OVR    0x20u  /* HIL pedal injection in use */
#define MSG_TF_LAMPCHK      0x40u
#define MSG_TF_CAL_DEF      0x80u
/* ECU_Status input flags */
#define MSG_SF_T1_OOR       0x01u
#define MSG_SF_T2_OOR       0x02u
#define MSG_SF_SET          0x04u
#define MSG_SF_CANCEL       0x08u
#define MSG_SF_BRAKE_PHYS   0x10u
/* HIL_Driver bits */
#define MSG_HF_PEDAL_OVR    0x01u
#define MSG_HF_BRAKE        0x02u
#define MSG_HF_SET          0x04u
#define MSG_HF_CANCEL       0x08u
#define MSG_HF_RAW_OVR      0x10u  /* inject raw ADC values for both tracks */
/* ECU_Status safety byte */
#define MSG_SB_STATE_MASK   0x03u  /* 0 NORMAL, 1 DEGRADED, 2 SAFE_STOP */
#define MSG_SB_BTO          0x04u
#define MSG_SB_MIL          0x08u
#define MSG_SB_RESET_SHIFT  4u     /* bits 4-5: reset reason of this start */

typedef struct {
    int16_t  torque_nm;
    uint16_t pedal_pm;
    uint8_t  flags;
    uint8_t  throttle_pct;
} msg_ecu_trq_t;

typedef struct {
    uint8_t set_kmh;
    uint8_t ping_echo;
    uint8_t ping_dwell;
    uint8_t safety;
    uint8_t in_flags;
    uint8_t last_dtc;
} msg_ecu_status_t;

typedef struct {
    uint16_t speed_c;   /* 0.01 km/h */
    uint8_t  ping;
    uint8_t  flags;
} msg_veh_speed_t;

typedef struct {
    uint16_t a;       /* pedal permille (PEDAL_OVR) or raw track 1 (RAW_OVR) */
    uint8_t  bits;
    uint16_t b;       /* raw track 2 (RAW_OVR) */
} msg_hil_driver_t;

/* pack: fills id/dlc/signals; D0/D1 counter are set later by e2e_protect */
void msg_pack_ecu_trq(const msg_ecu_trq_t *m, can_frame_t *f);
void msg_pack_ecu_status(const msg_ecu_status_t *m, can_frame_t *f);
void msg_pack_veh_speed(const msg_veh_speed_t *m, can_frame_t *f);
void msg_pack_hil_driver(const msg_hil_driver_t *m, can_frame_t *f);
void msg_unpack_veh_speed(const can_frame_t *f, msg_veh_speed_t *m);
void msg_unpack_hil_driver(const can_frame_t *f, msg_hil_driver_t *m);

void msg_put_u16(uint8_t *p, uint16_t v);
uint16_t msg_get_u16(const uint8_t *p);
void msg_put_u32(uint8_t *p, uint32_t v);

#ifdef __cplusplus
}
#endif
#endif
