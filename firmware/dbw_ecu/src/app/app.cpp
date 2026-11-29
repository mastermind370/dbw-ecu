/* app.cpp - Stage 3 application: bus, torque control, cruise, safety, diagnostics.
 *
 * Task table (10 ms base tick, run in table order within a tick):
 *   id name period offset budget  job
 *   0  rx    10 ms   0    600 us  received frames: E2E, plausibility, timeouts, diag routing
 *   1  in    10 ms   0    700 us  pedal (ADC or injection), buttons, safety monitors + DTCs
 *   2  ctl   10 ms   0    400 us  pedal map + cruise PI + safety limits -> torque, servo
 *   3  tx    10 ms   0    400 us  ECU_TrqReq + ECU_Status (E2E protected)
 *   4  cmd   10 ms   0    600 us  UDS/ISO-TP + tool commands, EEPROM jobs (1 byte/tick)
 *   5  lcd   10 ms   0    700 us  LCD refresh, <= 4 writes per tick
 *   6  hmi  100 ms   3    600 us  LCD text, MIL, buzzer patterns
 *   7  stat  20 ms   1    500 us  one DBG_Stats frame (rotating mux)
 *   8  tlm  100 ms   4    400 us  DBG_Pedal frame
 *   9  ram 1000 ms   5   1500 us  stack high-water scan
 *  10  hb   500 ms   9     50 us  heartbeat LED, watchdog-counter housekeeping
 * Background (idle loop): com_poll_rx(). The watchdog is kicked after every
 * completed tick, so a task that never returns causes a reset (SR-10).
 *
 * DIAG_Req 0x7E0:  D0 <= 0x07  UDS request (ISO-TP single frame)
 *                  D0 = 0x3X   ISO-TP flow control for a segmented response
 *                  otherwise   tool command: r i L H W D, test hooks O (overrun) X (hang)
 * DIAG_Resp 0x7E8: ISO-TP frames (D0 < 0x30) or tool replies (D0 = command char).
 */
#include <Arduino.h>
#include <stdio.h>
#include <string.h>

#include "app.h"
#include "com.h"
#include "../config.h"
#include "../params.h"
#include "../logic/sched.h"
#include "../logic/stats.h"
#include "../logic/pedal.h"
#include "../logic/debounce.h"
#include "../logic/cal_record.h"
#include "../logic/crc8.h"
#include "../logic/e2e.h"
#include "../logic/msgs.h"
#include "../logic/ctrl.h"
#include "../logic/dtc.h"
#include "../logic/safety.h"
#include "../logic/isotp.h"
#include "../logic/uds.h"
#include "../drivers/io.h"
#include "../drivers/throttle_servo.h"
#include "../drivers/lcd_display.h"
#include "../drivers/nvm.h"
#include "../drivers/ramstat.h"
#include "../drivers/wdt.h"

#define BIT(i) ((uint16_t)(1u << (i)))

static const pedal_limits_t k_limits = {
    T1_RAW_MIN, T1_RAW_MAX, T2_RAW_MIN, T2_RAW_MAX,
    CAL_T1_MIN_SPAN, CAL_T2_MIN_SPAN, CAL_RATIO_MIN_PM, CAL_RATIO_MAX_PM
};

/* ---- state ------------------------------------------------------------ */
static sched_t s_sched;
static pedal_cal_t s_cal;
static bool s_cal_from_ee;

/* pedal / inputs */
static uint16_t s_raw1, s_raw2, s_pm1, s_pm2;
static bool s_inj;                       /* HIL injection active this tick */
static debounce_t s_brake, s_set, s_cancel;
static bool s_set_edge, s_cancel_edge;

/* bus */
static e2e_rx_t s_rx_speed, s_rx_hil;
static e2e_tx_t s_tx_trq, s_tx_status;
static uint16_t s_speed_c;
static bool s_speed_valid, s_speed_seen, s_hil_valid;
static uint8_t s_speed_age, s_hil_age, s_plaus_rej;
static uint16_t s_speed_timeouts;
static uint8_t s_hil_timeouts;
static msg_hil_driver_t s_hil;
static uint8_t s_ping;
static uint32_t s_ping_t;
static uint8_t s_e2e_bad, s_e2e_good, s_pl_bad, s_pl_good;
static uint16_t s_diag_reqs;
static can_frame_t s_diag_req;
static bool s_diag_pending;

/* control + safety */
static ctrl_t s_ctrl;
static ctrl_out_t s_out;
static uint8_t s_prev_cr;
static safety_t s_safety;
static safety_out_t s_sout;
static uint8_t s_prev_state;
static uint16_t s_prev_ovr;
static uint8_t s_reset_reason, s_wdt_count;
static uint8_t s_last_dtc;               /* index + 1 of the last qualified failure */
static bool s_stable_marked;

/* DTC store */
static dtc_rec_t s_dtc[DTC_COUNT];
static uint16_t s_dtc_dirty, s_ff_erase;
static bool s_hdr_pending;
typedef struct { uint8_t idx; bool used; uint8_t data[DTC_FF_SIZE]; } ff_slot_t;
static ff_slot_t s_ff[2];
static uint8_t s_ff_drops;

/* NVM job scheduler */
enum { JOB_NONE = 0, JOB_CAL, JOB_HDR, JOB_REC, JOB_FF, JOB_ERASE };
static uint8_t s_job, s_job_slot;
static uint8_t s_nvm_buf[DTC_FF_SIZE];

/* calibration */
static pedal_capture_t s_cap;
static char s_cap_kind;
static uint16_t s_rest1, s_rest2, s_full1, s_full2;
static uint8_t s_cap_have;
static uint8_t s_ee_buf[CAL_REC_SIZE];
static pedal_cal_t s_pending_cal;
static char s_cal_op;                    /* pending/active calibration EEPROM op */
static bool s_cal_started;

/* diagnostics transport */
static isotp_tx_t s_tp;
static can_frame_t s_resp;
static bool s_resp_pending;
static bool s_reset_pending;

/* test hooks */
static uint8_t s_overrun_ticks;

/* HMI */
static uint16_t s_ram_free;
static uint8_t s_stat_idx;
static uint32_t s_buzz_bits;             /* one bit per 100 ms, LSB first */
static uint8_t s_hmi_cnt;
static uint32_t s_boot_ms;
static bool s_lamp;
static char s_line[17];

static void sat_inc16(uint16_t *c) { if (*c < 0xFFFFu) { (*c)++; } }
static uint8_t sat8(uint16_t v) { return (v > 255u) ? 255u : (uint8_t)v; }
static uint8_t low_bit(uint16_t m) { uint8_t i = 0u; while (!(m & 1u)) { m >>= 1; i++; } return i; }

/* ---- tool replies --------------------------------------------------------- */
static void resp_begin(char cmd, uint8_t status)
{
    memset(&s_resp, 0, sizeof s_resp);
    s_resp.id = MSG_ID_DIAG_RESP;
    s_resp.dlc = 8u;
    s_resp.data[0] = (uint8_t)cmd;
    s_resp.data[1] = status;
}
static void resp_send(void) { s_resp_pending = !com_send(&s_resp); }
static void respond(char cmd, uint8_t status) { resp_begin(cmd, status); resp_send(); }

/* ---- calibration ------------------------------------------------------------ */
static void set_default_cal(void)
{
    s_cal.t1.rest = CAL_DEF_T1_REST;
    s_cal.t1.full = CAL_DEF_T1_FULL;
    s_cal.t2.rest = CAL_DEF_T2_REST;
    s_cal.t2.full = CAL_DEF_T2_FULL;
    s_cal_from_ee = false;
}

static void load_cal(void)
{
    pedal_cal_t c;
    nvm_read(EE_ADDR_CAL, s_ee_buf, CAL_REC_SIZE);
    if (cal_record_decode(s_ee_buf, &c) == CAL_REC_OK &&
        pedal_cal_validate(&c, &k_limits) == PEDAL_CAL_OK) {
        s_cal = c;
        s_cal_from_ee = true;
    } else {
        set_default_cal();
    }
}

static void respond_info(void)
{
    uint32_t lo = (uint32_t)s_cal.t1.rest | ((uint32_t)s_cal.t1.full << 10) |
                  ((uint32_t)s_cal.t2.rest << 20) | ((uint32_t)(s_cal.t2.full & 3u) << 30);
    resp_begin('i', 0u);
    msg_put_u32(&s_resp.data[2], lo);
    s_resp.data[6] = (uint8_t)(s_cal.t2.full >> 2);
    s_resp.data[7] = s_cal_from_ee ? 1u : 0u;
    resp_send();
}

/* ---- DTC store ------------------------------------------------------------------ */
static void dtc_set_dirty_if_changed(uint8_t i, const dtc_rec_t *before)
{
    if (dtc_persist_differs(before, &s_dtc[i])) { s_dtc_dirty |= BIT(i); }
}

static void dtc_load(void)
{
    uint8_t h[5], b[DTC_REC_SIZE], i;
    nvm_read(EE_ADDR_DTC_HDR, h, 5u);
    if (h[0] != 'D' || h[1] != 'T' || h[2] != EE_DTC_VERSION || h[3] != DTC_COUNT ||
        h[4] != crc8_j1850(h, 4u)) {
        /* first start (or layout change): format the store */
        for (i = 0u; i < DTC_COUNT; i++) { dtc_clear(&s_dtc[i]); }
        s_dtc_dirty = (uint16_t)((1u << DTC_COUNT) - 1u);
        s_ff_erase = s_dtc_dirty;
        s_hdr_pending = true;
        return;
    }
    for (i = 0u; i < DTC_COUNT; i++) {
        nvm_read((uint16_t)(EE_ADDR_DTC + i * EE_DTC_STRIDE), b, DTC_REC_SIZE);
        if (!dtc_rec_decode(i, b, &s_dtc[i])) {
            dtc_clear(&s_dtc[i]);
            s_dtc_dirty |= BIT(i);
            s_ff_erase |= BIT(i);
        }
    }
}

static void dtc_new_cycle(void)
{
    uint8_t i;
    for (i = 0u; i < DTC_COUNT; i++) {
        dtc_rec_t before = s_dtc[i];
        dtc_cycle_start(&s_dtc[i]);
        dtc_set_dirty_if_changed(i, &before);
    }
}

static void capture_ff(uint8_t idx)
{
    uint8_t k;
    dtc_ff_t ff;
    for (k = 0u; k < 2u; k++) {
        if (!s_ff[k].used) { break; }
    }
    if (k >= 2u) { if (s_ff_drops < 255u) { s_ff_drops++; } return; }
    ff.uptime_s = (uint16_t)(millis() / 1000UL);
    ff.speed_c = s_speed_c;
    ff.pedal_pm = s_sout.pedal_pm;
    ff.torque_nm = s_out.torque_nm;
    ff.raw1 = s_raw1;
    ff.raw2 = s_raw2;
    ff.state = (uint8_t)((s_sout.state & 3u) | ((s_out.cruise_state & 3u) << 2) |
                         (s_brake.stable ? 0x10u : 0u) | (s_inj ? 0x20u : 0u));
    dtc_ff_encode(&ff, s_ff[k].data);
    s_ff[k].idx = idx;
    s_ff[k].used = true;
    s_ff_erase = (uint16_t)(s_ff_erase & ~BIT(idx));
}

static void dtc_apply_events(uint16_t fail, uint16_t pass)
{
    uint8_t i;
    for (i = 0u; i < DTC_COUNT; i++) {
        dtc_rec_t before = s_dtc[i];
        if (fail & BIT(i)) {
            if (dtc_fail(&s_dtc[i], dtc_mil(i))) {
                if (s_dtc[i].occ == 1u) { capture_ff(i); }   /* first occurrence */
                s_last_dtc = (uint8_t)(i + 1u);
            }
        } else if (pass & BIT(i)) {
            dtc_pass(&s_dtc[i]);
        }
        dtc_set_dirty_if_changed(i, &before);
    }
}

static bool mil_requested(void)
{
    uint8_t i;
    for (i = 0u; i < DTC_COUNT; i++) {
        if (s_dtc[i].status & DTC_ST_WIR) { return true; }
    }
    return false;
}

/* ---- NVM job scheduler: one EEPROM byte per tick ----------------------------- */
static void finish_cal_op(void)
{
    uint8_t rb[CAL_REC_SIZE];
    pedal_cal_t c;
    nvm_read(EE_ADDR_CAL, rb, CAL_REC_SIZE);
    if (s_cal_op == 'W') {
        if (cal_record_decode(rb, &c) == CAL_REC_OK && memcmp(&c, &s_pending_cal, sizeof c) == 0) {
            s_cal = c;
            s_cal_from_ee = true;
            s_cap_have = 0u;
            s_buzz_bits |= 1u;
            respond('W', 0u);
        } else {
            respond('W', 2u);
        }
    } else {
        respond('D', (cal_record_decode(rb, &c) != CAL_REC_OK) ? 0u : 2u);
    }
    s_cal_op = 0;
    s_cal_started = false;
}

static bool nvm_idle(void)
{
    return !nvm_busy() && s_job == JOB_NONE && !s_hdr_pending && s_dtc_dirty == 0u &&
           s_ff_erase == 0u && !s_ff[0].used && !s_ff[1].used && s_cal_op == 0;
}

static void nvm_service(void)
{
    uint8_t i;
    static uint8_t s_erased[DTC_FF_SIZE];
    if (nvm_busy()) { nvm_step(); return; }
    if (s_job == JOB_CAL) { finish_cal_op(); }
    if (s_job == JOB_FF) { s_ff[s_job_slot].used = false; }
    s_job = JOB_NONE;

    if (s_cal_op != 0 && !s_cal_started) {
        nvm_write_start(EE_ADDR_CAL, s_ee_buf, (s_cal_op == 'W') ? CAL_REC_SIZE : 2u);
        s_cal_started = true;
        s_job = JOB_CAL;
        return;
    }
    if (s_hdr_pending) {
        s_nvm_buf[0] = 'D'; s_nvm_buf[1] = 'T'; s_nvm_buf[2] = EE_DTC_VERSION; s_nvm_buf[3] = DTC_COUNT;
        s_nvm_buf[4] = crc8_j1850(s_nvm_buf, 4u);
        nvm_write_start(EE_ADDR_DTC_HDR, s_nvm_buf, 5u);
        s_hdr_pending = false;
        s_job = JOB_HDR;
        return;
    }
    if (s_dtc_dirty) {
        i = low_bit(s_dtc_dirty);
        s_dtc_dirty = (uint16_t)(s_dtc_dirty & ~BIT(i));
        dtc_rec_encode(i, &s_dtc[i], s_nvm_buf);
        nvm_write_start((uint16_t)(EE_ADDR_DTC + i * EE_DTC_STRIDE), s_nvm_buf, DTC_REC_SIZE);
        s_job = JOB_REC;
        return;
    }
    for (i = 0u; i < 2u; i++) {
        if (s_ff[i].used) {
            nvm_write_start((uint16_t)(EE_ADDR_DTC + s_ff[i].idx * EE_DTC_STRIDE + DTC_REC_SIZE),
                            s_ff[i].data, DTC_FF_SIZE);
            s_job = JOB_FF;
            s_job_slot = i;
            return;
        }
    }
    if (s_ff_erase) {
        i = low_bit(s_ff_erase);
        s_ff_erase = (uint16_t)(s_ff_erase & ~BIT(i));
        memset(s_erased, 0xFF, sizeof s_erased);
        nvm_write_start((uint16_t)(EE_ADDR_DTC + i * EE_DTC_STRIDE + DTC_REC_SIZE), s_erased, DTC_FF_SIZE);
        s_job = JOB_ERASE;
    }
}

/* ---- UDS callbacks ------------------------------------------------------------- */
static bool standstill(void)
{
    return !s_speed_valid || s_speed_c < STANDSTILL_C;
}

static bool uds_read_ff(uint8_t idx, uint8_t ff[DTC_FF_SIZE])
{
    uint8_t k;
    dtc_ff_t tmp;
    for (k = 0u; k < 2u; k++) {
        if (s_ff[k].used && s_ff[k].idx == idx) { memcpy(ff, s_ff[k].data, DTC_FF_SIZE); return true; }
    }
    if (s_ff_erase & BIT(idx)) { return false; }
    nvm_read((uint16_t)(EE_ADDR_DTC + idx * EE_DTC_STRIDE + DTC_REC_SIZE), ff, DTC_FF_SIZE);
    return dtc_ff_decode(ff, &tmp);
}

static uint8_t uds_clear_all(void)
{
    uint8_t i;
    if (!standstill() || s_sout.pedal_pm >= SAFETY_RELEASED_PM) { return UDS_NRC_CNC; }
    for (i = 0u; i < DTC_COUNT; i++) {
        dtc_rec_t before = s_dtc[i];
        dtc_clear(&s_dtc[i]);
        dtc_set_dirty_if_changed(i, &before);
    }
    s_ff_erase = (uint16_t)((1u << DTC_COUNT) - 1u);
    s_ff[0].used = s_ff[1].used = false;
    if (s_job == JOB_FF) { s_job = JOB_ERASE; }   /* slot data no longer valid */
    safety_clear(&s_safety);
    s_last_dtc = 0u;
    wdt_mark_stable();
    s_wdt_count = 0u;
    return 0u;
}

static uint8_t uds_read_did(uint16_t did, uint8_t *o, uint8_t max, uint8_t *len)
{
    if (max < 8u) { return UDS_NRC_ROOR; }
    switch (did) {
    case 0xF189:
        memcpy(o, FW_VERSION, sizeof(FW_VERSION) - 1u);
        *len = (uint8_t)(sizeof(FW_VERSION) - 1u);
        return 0u;
    case 0xFD00:
        o[0] = s_sout.state;
        o[1] = (uint8_t)((s_sout.bto ? 1u : 0u) | (mil_requested() ? 2u : 0u) |
                         (s_safety.stop_latched ? 4u : 0u));
        msg_put_u16(&o[2], s_sout.failed);
        msg_put_u16(&o[4], s_sout.latched);
        o[6] = s_reset_reason;
        o[7] = s_wdt_count;
        *len = 8u;
        return 0u;
    case 0xFD01:
        msg_put_u16(&o[0], (uint16_t)(millis() / 1000UL));
        msg_put_u16(&o[2], s_speed_c);
        msg_put_u16(&o[4], s_sout.pedal_pm);
        msg_put_u16(&o[6], (uint16_t)s_out.torque_nm);
        *len = 8u;
        return 0u;
    default:
        return UDS_NRC_ROOR;
    }
}

static uint8_t uds_ecu_reset(uint8_t type)
{
    (void)type;
    if (!standstill()) { return UDS_NRC_CNC; }
    s_reset_pending = true;                    /* after the response is sent */
    return 0u;
}

static const uds_ctx_t k_uds = { s_dtc, uds_read_ff, uds_clear_all, uds_read_did, uds_ecu_reset };

/* ---- tasks ----------------------------------------------------------------- */
static void task_rx(void)
{
    can_frame_t f;
    uint32_t t;
    bool got_speed = false, got_hil = false;
    s_e2e_bad = s_e2e_good = s_pl_bad = s_pl_good = 0u;

    while (com_pop(&f, &t)) {
        switch (f.id) {
        case MSG_ID_VEH_SPEED: {
            e2e_status_t st = e2e_check(&s_rx_speed, &f);
            if (e2e_accepted(st)) {
                msg_veh_speed_t m;
                bool resync = !s_speed_valid || s_plaus_rej >= 3u;
                msg_unpack_veh_speed(&f, &m);
                if (s_e2e_good < 255u) { s_e2e_good++; }
                got_speed = true;                  /* alive, even if implausible */
                s_ping = m.ping;
                s_ping_t = t;
                if (resync || safety_speed_plausible(s_speed_c, m.speed_c,
                                                     (st == E2E_OK_LOST) ? 2u : 1u)) {
                    if (!resync && s_pl_good < 255u) { s_pl_good++; }
                    s_speed_c = (m.speed_c > SAFETY_SPEED_MAX_C) ? SAFETY_SPEED_MAX_C : m.speed_c;
                    s_plaus_rej = 0u;
                } else {
                    if (s_pl_bad < 255u) { s_pl_bad++; }
                    s_plaus_rej++;
                }
            } else if (s_e2e_bad < 255u) {
                s_e2e_bad++;
            }
            break;
        }
        case MSG_ID_HIL_DRIVER:
            if (e2e_accepted(e2e_check(&s_rx_hil, &f))) {
                msg_unpack_hil_driver(&f, &s_hil);
                got_hil = true;
            }
            break;
        case MSG_ID_DIAG_REQ:
            sat_inc16(&s_diag_reqs);
            if (f.dlc >= 1u && (f.data[0] & 0xF0u) == 0x30u) {
                isotp_on_fc(&s_tp, &f);
            } else if (!s_diag_pending && f.dlc >= 1u) {
                s_diag_req = f;
                s_diag_pending = true;
            }
            break;
        default:
            break;
        }
    }
    if (got_speed) {
        s_speed_age = 0u;
        s_speed_valid = true;
        s_speed_seen = true;          /* enable condition for U0121 monitoring */
    } else if (s_speed_age < 255u) {
        s_speed_age++;
        if (s_speed_age > SPEED_TIMEOUT_TICKS && s_speed_valid) {
            s_speed_valid = false;
            sat_inc16(&s_speed_timeouts);
        }
    }
    if (got_hil) {
        s_hil_age = 0u;
        s_hil_valid = true;
    } else if (s_hil_age < 255u) {
        s_hil_age++;
        if (s_hil_age > HIL_TIMEOUT_TICKS && s_hil_valid) {
            s_hil_valid = false;
            if (s_hil_timeouts < 255u) { s_hil_timeouts++; }
        }
    }
}

static void task_input(void)
{
    uint8_t vbits = 0u;
    safety_in_t si;
    uint16_t ovr;

    if (s_overrun_ticks > 0u) {        /* test hook: make this tick overrun */
        uint32_t t0 = (uint32_t)micros();
        s_overrun_ticks--;
        while ((uint32_t)micros() - t0 < 11000UL) { }
    }

#if HIL_INJECTION
    if (s_hil_valid) { vbits = s_hil.bits; }
#endif
    s_inj = (vbits & (MSG_HF_RAW_OVR | MSG_HF_PEDAL_OVR)) != 0u;
    if (vbits & MSG_HF_RAW_OVR) {
        s_raw1 = (s_hil.a > 1023u) ? 1023u : s_hil.a;
        s_raw2 = (s_hil.b > 1023u) ? 1023u : s_hil.b;
    } else if (vbits & MSG_HF_PEDAL_OVR) {
        s_raw1 = pedal_pm_to_raw(s_hil.a, &s_cal.t1, PEDAL_DEADBAND_PM);
        s_raw2 = pedal_pm_to_raw(s_hil.a, &s_cal.t2, PEDAL_DEADBAND_PM);
    } else {
        s_raw1 = io_adc_read(PIN_APP1);
        s_raw2 = io_adc_read(PIN_APP2);
    }
    s_pm1 = pedal_raw_to_pm(s_raw1, &s_cal.t1, PEDAL_DEADBAND_PM);
    s_pm2 = pedal_raw_to_pm(s_raw2, &s_cal.t2, PEDAL_DEADBAND_PM);

    debounce_update(&s_brake, io_button_pressed(PIN_BRAKE) || (vbits & MSG_HF_BRAKE));
    debounce_update(&s_set, io_button_pressed(PIN_CRUISE_SET) || (vbits & MSG_HF_SET));
    debounce_update(&s_cancel, io_button_pressed(PIN_CRUISE_CANCEL) || (vbits & MSG_HF_CANCEL));
    s_set_edge = s_set.changed && s_set.stable;
    s_cancel_edge = s_cancel.changed && s_cancel.stable;

    /* ---- safety monitors ---- */
    ovr = (uint16_t)(s_sched.overruns + s_sched.missed);
    si.overrun = ovr > s_prev_ovr;
    s_prev_ovr = ovr;
    si.raw1 = s_raw1; si.raw2 = s_raw2;
    si.pm1 = s_pm1;   si.pm2 = s_pm2;
    si.brake = s_brake.stable;
    si.speed_timeout = s_speed_seen && !s_speed_valid;
    si.e2e_bad = s_e2e_bad;  si.e2e_good = s_e2e_good;
    si.plaus_bad = s_pl_bad; si.plaus_good = s_pl_good;
    safety_step(&s_safety, &si, &s_sout);
    dtc_apply_events(s_sout.ev_fail, s_sout.ev_pass);

    /* HMI reactions to safety events */
    if (s_sout.state != s_prev_state) {
        if (s_sout.state == SAFETY_DEGRADED) { s_buzz_bits |= 0x15u; }         /* 3 beeps */
        if (s_sout.state == SAFETY_SAFE_STOP) { s_buzz_bits = 0x55555555UL; }  /* 3.2 s */
        s_prev_state = s_sout.state;
    }
    if (s_sout.ev_fail & BIT(DTC_BTO)) { s_buzz_bits |= 1u; }

    /* calibration capture (always on the real ADC tracks) */
    if (s_cap_kind != 0 && !s_resp_pending && !s_inj) {
        if (pedal_capture_add(&s_cap, s_raw1, s_raw2)) {
            uint16_t a1, a2;
            bool stable = pedal_capture_result(&s_cap, CAL_MAX_SPREAD, &a1, &a2);
            if (stable) {
                if (s_cap_kind == 'L') { s_rest1 = a1; s_rest2 = a2; s_cap_have |= 1u; }
                else                   { s_full1 = a1; s_full2 = a2; s_cap_have |= 2u; }
            }
            resp_begin(s_cap_kind, stable ? 0u : 1u);
            msg_put_u16(&s_resp.data[2], a1);
            msg_put_u16(&s_resp.data[4], a2);
            resp_send();
            s_cap_kind = 0;
        }
    }
    s_lamp = (millis() - s_boot_ms) < LAMP_CHECK_MS;
}

static void task_control(void)
{
    ctrl_in_t in;
    in.pedal_pm = s_sout.pedal_pm;
    in.pedal_valid = s_sout.pedal_valid;
    in.speed_c = s_speed_c;
    in.speed_valid = s_speed_valid && s_sout.speed_usable;
    in.brake = s_brake.stable;
    in.set_edge = s_set_edge;
    in.cancel_edge = s_cancel_edge;
    in.cruise_inhibit = s_sout.cruise_inhibit;
    in.torque_max_nm = s_sout.torque_max_nm;
    ctrl_step(&s_ctrl, &in, &s_out);
    throttle_set_pm(s_out.throttle_pm);
    {
        bool was = s_prev_cr >= CR_ACTIVE, is = s_out.cruise_state >= CR_ACTIVE;
        if (was != is) { s_buzz_bits |= 1u; }
        s_prev_cr = s_out.cruise_state;
    }
}

static uint8_t trq_flags(void)
{
    uint8_t f = (uint8_t)(s_out.cruise_state & MSG_TF_CRUISE_MASK);
    if (s_brake.stable)                          { f |= MSG_TF_BRAKE; }
    if (!s_sout.pedal_valid)                     { f |= MSG_TF_PEDAL_FAULT; }
    if (!(s_speed_valid && s_sout.speed_usable)) { f |= MSG_TF_SPEED_INVAL; }
    if (s_inj)                                   { f |= MSG_TF_PEDAL_OVR; }
    if (s_lamp)                                  { f |= MSG_TF_LAMPCHK; }
    if (!s_cal_from_ee)                          { f |= MSG_TF_CAL_DEF; }
    return f;
}

static void task_tx(void)
{
    can_frame_t f;
    msg_ecu_trq_t t;
    msg_ecu_status_t st;
    uint32_t dwell;

    t.torque_nm = s_out.torque_nm;
    t.pedal_pm = s_sout.pedal_pm;
    t.flags = trq_flags();
    t.throttle_pct = (uint8_t)((s_out.throttle_pm + 5u) / 10u);
    msg_pack_ecu_trq(&t, &f);
    e2e_protect(&s_tx_trq, &f);
    (void)com_send(&f);

    dwell = ((uint32_t)micros() - s_ping_t) / 100UL;
    st.set_kmh = s_out.set_kmh;
    st.ping_echo = s_ping;
    st.ping_dwell = (uint8_t)((dwell > 255UL) ? 255UL : dwell);
    st.safety = (uint8_t)((s_sout.state & MSG_SB_STATE_MASK) | (s_sout.bto ? MSG_SB_BTO : 0u) |
                          (mil_requested() ? MSG_SB_MIL : 0u) |
                          ((s_reset_reason & 3u) << MSG_SB_RESET_SHIFT));
    st.in_flags = (uint8_t)(((s_raw1 < T1_RAW_MIN || s_raw1 > T1_RAW_MAX) ? MSG_SF_T1_OOR : 0u) |
                            ((s_raw2 < T2_RAW_MIN || s_raw2 > T2_RAW_MAX) ? MSG_SF_T2_OOR : 0u) |
                            (io_button_pressed(PIN_CRUISE_SET) ? MSG_SF_SET : 0u) |
                            (io_button_pressed(PIN_CRUISE_CANCEL) ? MSG_SF_CANCEL : 0u) |
                            (io_button_pressed(PIN_BRAKE) ? MSG_SF_BRAKE_PHYS : 0u));
    st.last_dtc = s_last_dtc;
    msg_pack_ecu_status(&st, &f);
    e2e_protect(&s_tx_status, &f);
    (void)com_send(&f);
}

static void reset_stats(void)
{
    sched_request_reset(&s_sched);
    e2e_rx_reset_counts(&s_rx_speed);
    e2e_rx_reset_counts(&s_rx_hil);
    com_reset_counts();
    s_speed_timeouts = 0u;
    s_hil_timeouts = 0u;
    s_diag_reqs = 0u;
    s_prev_ovr = 0u;
}

static void handle_tool_cmd(char c, uint8_t arg)
{
    pedal_cal_status_t st;
    switch (c) {
    case 'r':
        reset_stats();
        respond('r', 0u);
        break;
    case 'i':
        respond_info();
        break;
    case 'L':
    case 'H':
        pedal_capture_start(&s_cap, CAL_SAMPLES);
        s_cap_kind = c;
        break;
    case 'W':
        if (s_cap_have != 3u) { respond('W', 1u); break; }
        s_pending_cal.t1.rest = s_rest1;
        s_pending_cal.t1.full = s_full1;
        s_pending_cal.t2.rest = s_rest2;
        s_pending_cal.t2.full = s_full2;
        st = pedal_cal_validate(&s_pending_cal, &k_limits);
        if (st != PEDAL_CAL_OK) { respond('W', (uint8_t)(0x10u + (uint8_t)st)); break; }
        cal_record_encode(&s_pending_cal, s_ee_buf);
        s_cal_op = 'W';
        break;
    case 'D':
        set_default_cal();
        s_cap_have = 0u;
        memset(s_ee_buf, 0xFF, 2u);
        s_cal_op = 'D';
        break;
#if HIL_INJECTION
    case 'O':                                  /* overrun the next `arg` ticks */
        s_overrun_ticks = (arg == 0u) ? 1u : arg;
        respond('O', 0u);
        break;
    case 'X':                                  /* stop kicking the watchdog */
        wdt_test_hang();
        break;
#endif
    default:
        respond(c, 0xFFu);
        break;
    }
}

static void task_cmd(void)
{
    can_frame_t f;
    nvm_service();
    isotp_tick(&s_tp);
    if (isotp_next(&s_tp, &f) && com_send(&f)) { isotp_sent(&s_tp); }
    if (s_resp_pending) { resp_send(); return; }
    /* like NvM_WriteAll before shutdown: finish EEPROM writes, then reset */
    if (s_reset_pending && !isotp_busy(&s_tp) && nvm_idle()) { wdt_software_reset(); }
    if (!s_diag_pending || s_cap_kind != 0 || s_cal_op != 0) { return; }
    if (s_diag_req.data[0] <= 0x07u) {         /* UDS over ISO-TP */
        uint8_t req[7], n, len;
        if (isotp_busy(&s_tp)) { return; }     /* previous response still going */
        s_diag_pending = false;
        if (!isotp_rx_sf(&s_diag_req, req, &n)) { return; }
        len = uds_handle(&k_uds, req, n, s_tp.buf, ISOTP_BUF);
        if (len) { (void)isotp_start(&s_tp, len); }
        return;
    }
    s_diag_pending = false;
    handle_tool_cmd((char)s_diag_req.data[0], (s_diag_req.dlc > 1u) ? s_diag_req.data[1] : 0u);
}

static void task_lcd(void)
{
    (void)lcd_flush(LCD_MAX_WRITES_TICK);
}

static void task_hmi(void)
{
    static const char *const k_cr[4] = { "OFF", "STB", "ACT", "OVR" };
    char set[5];
    const char *flag, *tok;
    bool fault = s_sout.state != SAFETY_NORMAL;

    s_hmi_cnt = (uint8_t)((s_hmi_cnt + 1u) % 10u);
    if (s_sout.state == SAFETY_SAFE_STOP) { io_mil_set(s_hmi_cnt < 5u); }   /* 1 Hz blink */
    else { io_mil_set(s_lamp || fault || mil_requested()); }
    io_buzzer_set((s_buzz_bits & 1u) != 0u);
    s_buzz_bits >>= 1;

    if (s_lamp) {
        lcd_set_line(0, FW_NAME " " FW_STAGE);
        lcd_set_line(1, "lamp check " FW_VERSION);
        return;
    }
    if (s_cap_kind != 0) {
        snprintf(s_line, sizeof s_line, "CAL capture %c", s_cap_kind);
        lcd_set_line(0, s_line);
        lcd_set_line(1, "hold pedal still");
        return;
    }
    if (fault && s_last_dtc != 0u) {
        char code[6];
        dtc_format(dtc_code((uint8_t)(s_last_dtc - 1u)), code);
        snprintf(s_line, sizeof s_line, "%s %s", code,
                 (s_sout.state == SAFETY_SAFE_STOP) ? "SAFE STOP" : "LIMP HOME");
    } else {
        if (s_out.set_kmh != 0u) { snprintf(set, sizeof set, "%4u", (unsigned)s_out.set_kmh); }
        else                     { memcpy(set, " ---", 5); }
        if (s_speed_valid) {
            unsigned v = (unsigned)((s_speed_c + 5u) / 10u);
            if (v > 9999u) { v = 9999u; }
            snprintf(s_line, sizeof s_line, "SPD%3u.%u SET%s", v / 10u, v % 10u, set);
        } else {
            snprintf(s_line, sizeof s_line, "SPD --.- SET%s", set);
        }
    }
    lcd_set_line(0, s_line);

    tok = (s_sout.state == SAFETY_SAFE_STOP) ? "STP" :
          ((s_sout.state == SAFETY_DEGRADED) ? "LMP" : k_cr[s_out.cruise_state & 3u]);
    flag = s_sout.bto ? "BT" : (!s_sout.pedal_valid ? "FT" : (!s_speed_valid ? "TO" :
           (s_brake.stable ? "BK" : (s_inj ? "HL" : "OK"))));
    snprintf(s_line, sizeof s_line, "TQ%5d %s %s", (int)s_out.torque_nm, tok, flag);
    lcd_set_line(1, s_line);
}

#define N_TASKS 11u
#define N_STAT  (N_TASKS + 10u)

static void task_stat(void)
{
    can_frame_t f;
    uint8_t i = s_stat_idx;
    memset(&f, 0, sizeof f);
    f.id = MSG_ID_DBG_STATS;
    f.dlc = 8u;
    if (i < s_sched.n) {
        const sched_task_t *t = &s_sched.tasks[i];
        f.data[0] = i;
        f.data[1] = sat8(t->budget_viol);
        msg_put_u16(&f.data[2], stat16_avg(&t->exec));
        msg_put_u16(&f.data[4], t->exec.max);
        msg_put_u16(&f.data[6], sat_u16(t->exec.n));
    } else {
        uint8_t m = (uint8_t)(0x40u + (i - s_sched.n));
        f.data[0] = m;
        switch (m) {
        case 0x40:
            msg_put_u32(&f.data[1], s_sched.ticks);
            msg_put_u16(&f.data[5], stat16_avg(&s_sched.late));
            break;
        case 0x41:
            msg_put_u16(&f.data[1], s_sched.late.max);
            msg_put_u16(&f.data[3], stat16_min(&s_sched.period));
            msg_put_u16(&f.data[5], s_sched.period.max);
            break;
        case 0x42:
            msg_put_u16(&f.data[1], stat16_avg(&s_sched.busy));
            msg_put_u16(&f.data[3], s_sched.busy.max);
            msg_put_u16(&f.data[5], s_sched.missed);
            f.data[7] = sat8(s_sched.overruns);
            break;
        case 0x43:
            msg_put_u16(&f.data[1], s_ram_free);
            msg_put_u16(&f.data[3], com_tx_drops());
            msg_put_u16(&f.data[5], (uint16_t)(millis() / 1000UL));
            break;
        case 0x44:
            msg_put_u32(&f.data[1], s_rx_speed.ok);
            msg_put_u16(&f.data[5], s_rx_speed.crc_err);
            break;
        case 0x45:
            msg_put_u16(&f.data[1], s_rx_speed.seq_err);
            msg_put_u16(&f.data[3], s_rx_speed.repeated);
            msg_put_u16(&f.data[5], s_rx_speed.lost);
            f.data[7] = sat8(s_rx_speed.bad_dlc);
            break;
        case 0x46:
            msg_put_u16(&f.data[1], com_framing_errors());
            msg_put_u16(&f.data[3], s_speed_timeouts);
            msg_put_u16(&f.data[5], com_queue_overflows());
            break;
        case 0x47:
            msg_put_u32(&f.data[1], s_rx_hil.ok);
            msg_put_u16(&f.data[5], (uint16_t)(s_rx_hil.crc_err + s_rx_hil.seq_err));
            f.data[7] = s_hil_timeouts;
            break;
        case 0x48:
            msg_put_u32(&f.data[1], com_tx_frames());
            msg_put_u16(&f.data[5], s_diag_reqs);
            break;
        default: /* 0x49 safety */
            f.data[1] = s_sout.state;
            msg_put_u16(&f.data[2], s_sout.failed);
            msg_put_u16(&f.data[4], s_sout.latched);
            f.data[6] = s_reset_reason;
            f.data[7] = s_wdt_count;
            break;
        }
    }
    if (com_send(&f)) {
        s_stat_idx = (uint8_t)((i + 1u) % N_STAT);
    }
}

static void task_tlm(void)
{
    can_frame_t f;
    f.id = MSG_ID_DBG_PEDAL;
    f.dlc = 8u;
    msg_put_u16(&f.data[0], s_raw1);
    msg_put_u16(&f.data[2], s_raw2);
    msg_put_u16(&f.data[4], s_pm1);
    msg_put_u16(&f.data[6], s_pm2);
    (void)com_send(&f);
}

static void task_ram(void) { s_ram_free = ram_free_min(); }

static void task_hb(void)
{
    io_heartbeat_toggle();
    if (!s_stable_marked && (millis() - s_boot_ms) > STABLE_UPTIME_MS) {
        wdt_mark_stable();               /* 10 s without a reset: not "consecutive" */
        s_stable_marked = true;
    }
}

/* name, fn, period_ticks, offset_ticks, budget_us (runtime fields zeroed) */
static sched_task_t s_tasks[N_TASKS] = {
    { "rx",   task_rx,      1,   0,  600, 0, 0, {0, 0, 0, 0} },
    { "in",   task_input,   1,   0,  700, 0, 0, {0, 0, 0, 0} },
    { "ctl",  task_control, 1,   0,  400, 0, 0, {0, 0, 0, 0} },
    { "tx",   task_tx,      1,   0,  400, 0, 0, {0, 0, 0, 0} },
    { "cmd",  task_cmd,     1,   0,  600, 0, 0, {0, 0, 0, 0} },
    { "lcd",  task_lcd,     1,   0,  700, 0, 0, {0, 0, 0, 0} },
    { "hmi",  task_hmi,     10,  3,  600, 0, 0, {0, 0, 0, 0} },
    { "stat", task_stat,    2,   1,  500, 0, 0, {0, 0, 0, 0} },
    { "tlm",  task_tlm,     10,  4,  400, 0, 0, {0, 0, 0, 0} },
    { "ram",  task_ram,     100, 5, 1500, 0, 0, {0, 0, 0, 0} },
    { "hb",   task_hb,      50,  9,   50, 0, 0, {0, 0, 0, 0} },
};

static uint32_t clock_us(void)
{
    return (uint32_t)micros();
}

/* ---- entry points ----------------------------------------------------- */
void app_setup(void)
{
    wdt_boot(&s_reset_reason, &s_wdt_count);
    ram_paint();
    io_init();
    throttle_init();
    Serial.begin(SERIAL_BAUD);
    lcd_init();
    com_init();
    load_cal();
    dtc_load();
    dtc_new_cycle();

    debounce_init(&s_brake, DEBOUNCE_TICKS, io_button_pressed(PIN_BRAKE));
    debounce_init(&s_set, DEBOUNCE_TICKS, io_button_pressed(PIN_CRUISE_SET));
    debounce_init(&s_cancel, DEBOUNCE_TICKS, io_button_pressed(PIN_CRUISE_CANCEL));

    e2e_rx_init(&s_rx_speed, MSG_ID_VEH_SPEED, 8u, E2E_MAX_DELTA);
    e2e_rx_init(&s_rx_hil, MSG_ID_HIL_DRIVER, 8u, E2E_MAX_DELTA);
    e2e_tx_init(&s_tx_trq, MSG_ID_ECU_TRQ);
    e2e_tx_init(&s_tx_status, MSG_ID_ECU_STATUS);
    isotp_init(&s_tp, MSG_ID_DIAG_RESP);
    ctrl_init(&s_ctrl);
    memset(&s_out, 0, sizeof s_out);

    safety_init(&s_safety, s_reset_reason == RESET_WATCHDOG, s_wdt_count, !s_cal_from_ee, &s_sout);
    dtc_apply_events(s_sout.ev_fail, 0u);
    s_sout.state = s_safety.state;
    s_sout.pedal_valid = false;          /* until the first input task */
    s_sout.torque_max_nm = 0;
    s_prev_state = s_sout.state;

    resp_begin('B', 0u);
    s_resp.data[2] = FW_VER_MAJOR;
    s_resp.data[3] = FW_VER_MINOR;
    s_resp.data[4] = FW_VER_PATCH;
    s_resp.data[5] = FW_STAGE_NUM;
    s_resp.data[6] = (uint8_t)((s_cal_from_ee ? 1u : 0u) | ((s_reset_reason & 3u) << 1) |
                               ((s_wdt_count > 7u ? 7u : s_wdt_count) << 3));
    s_resp.data[7] = N_TASKS;
    resp_send();

    s_boot_ms = millis();
    s_lamp = true;
    s_buzz_bits = 1u;
    io_mil_set(true);

    if (!sched_init(&s_sched, s_tasks, N_TASKS, TICK_US, clock_us)) {
        for (;;) { io_mil_set(true); }
    }
    sched_start(&s_sched);
    wdt_start();
}

void app_loop(void)
{
    if (sched_poll(&s_sched)) {
        wdt_kick();      /* only after a complete tick */
    } else {
        com_poll_rx();
    }
}
