/* ctrl.h - torque control law (pure logic). The firmware's control task and
 * the SIL test library call exactly this function.
 *   driver torque = pedal map(pedal, speed)       (pedal invalid -> pedal 0)
 *   cruise engaged: request = max(cruise torque, driver torque)
 *   request = min(request, safety torque limit)
 *   throttle actuator position = max(request, 0) / CTRL_T_FULL_NM */
#ifndef DBW_CTRL_H
#define DBW_CTRL_H

#include <stdint.h>
#include <stdbool.h>
#include "cruise.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CTRL_T_FULL_NM 2400

typedef struct {
    uint16_t pedal_pm;
    bool     pedal_valid;
    uint16_t speed_c;
    bool     speed_valid;
    bool     brake;
    bool     set_edge;
    bool     cancel_edge;
    bool     cruise_inhibit;  /* safety: cruise not allowed (forces OFF) */
    int16_t  torque_max_nm;   /* safety: limp-home / safe-stop torque cap */
} ctrl_in_t;

typedef struct {
    int16_t  torque_nm;    /* final wheel torque request */
    int16_t  driver_nm;
    int16_t  cruise_nm;
    uint8_t  cruise_state; /* cr_state_t */
    uint8_t  set_kmh;      /* 0 if no set speed */
    uint8_t  ref_kmh;
    uint16_t throttle_pm;
} ctrl_out_t;

typedef struct {
    cruise_t cr;
    uint16_t speed_c;      /* last valid speed (held when invalid) */
} ctrl_t;

void    ctrl_init(ctrl_t *c);
void    ctrl_step(ctrl_t *c, const ctrl_in_t *in, ctrl_out_t *out);
int16_t ctrl_pedal_map(uint16_t pedal_pm, uint16_t speed_c);

#ifdef __cplusplus
}
#endif
#endif
