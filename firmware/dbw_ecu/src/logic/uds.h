/* uds.h - UDS (ISO 14229-1) server subset (pure logic):
 *   0x11 ECUReset (0x01 hardReset)
 *   0x14 ClearDiagnosticInformation (group 0xFFFFFF only)
 *   0x19 ReadDTCInformation: 0x01 number by status mask, 0x02 DTCs by status
 *        mask, 0x04 snapshot (freeze frame) by DTC, 0x0A supported DTCs
 *   0x22 ReadDataByIdentifier
 *   0x3E TesterPresent
 * DTCs use the SAE J2012 2-byte code + failure-type byte 0x00. */
#ifndef DBW_UDS_H
#define DBW_UDS_H

#include <stdint.h>
#include <stdbool.h>
#include "dtc.h"

#ifdef __cplusplus
extern "C" {
#endif

#define UDS_NRC_SNS   0x11u  /* serviceNotSupported */
#define UDS_NRC_SFNS  0x12u  /* subFunctionNotSupported */
#define UDS_NRC_IMLOIF 0x13u /* incorrectMessageLengthOrInvalidFormat */
#define UDS_NRC_CNC   0x22u  /* conditionsNotCorrect */
#define UDS_NRC_ROOR  0x31u  /* requestOutOfRange */
#define UDS_STATUS_AVAIL 0xFFu
#define UDS_FF_DID    0xDF00u /* identifier of the freeze-frame record */

typedef struct {
    const dtc_rec_t *recs;                                  /* DTC_COUNT entries */
    bool    (*read_ff)(uint8_t idx, uint8_t ff[DTC_FF_SIZE]);
    uint8_t (*clear_all)(void);                             /* 0 or NRC */
    uint8_t (*read_did)(uint16_t did, uint8_t *out, uint8_t max, uint8_t *len);
    uint8_t (*ecu_reset)(uint8_t type);                     /* 0 or NRC */
} uds_ctx_t;

/* Returns response length (0 = no response). */
uint8_t uds_handle(const uds_ctx_t *c, const uint8_t *req, uint8_t n, uint8_t *resp, uint8_t max);

#ifdef __cplusplus
}
#endif
#endif
