/* cal_record.h - pedal calibration record serialisation for EEPROM.
 * Layout (little endian), 12 bytes:
 *  [0..1] magic 0xCA1B  [2] version  [3..4] t1.rest  [5..6] t1.full
 *  [7..8] t2.rest  [9..10] t2.full  [11] CRC-8 J1850 over bytes 0..10 */
#ifndef DBW_CAL_RECORD_H
#define DBW_CAL_RECORD_H

#include <stdint.h>
#include "pedal.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CAL_REC_SIZE    12u
#define CAL_REC_MAGIC   0xCA1Bu
#define CAL_REC_VERSION 1u

typedef enum {
    CAL_REC_OK = 0,
    CAL_REC_ERR_MAGIC = 1,
    CAL_REC_ERR_VERSION = 2,
    CAL_REC_ERR_CRC = 3
} cal_rec_status_t;

void cal_record_encode(const pedal_cal_t *cal, uint8_t out[CAL_REC_SIZE]);
cal_rec_status_t cal_record_decode(const uint8_t in[CAL_REC_SIZE], pedal_cal_t *cal);

#ifdef __cplusplus
}
#endif
#endif
