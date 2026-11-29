/* crc8.h - CRC-8 SAE J1850 (AUTOSAR Crc_CalculateCRC8).
 * poly 0x1D, init 0xFF, xor-out 0xFF, no reflection. Check("123456789") = 0x4B.
 * Used for the EEPROM calibration record now and E2E protection in Stage 2. */
#ifndef DBW_CRC8_H
#define DBW_CRC8_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CRC8_J1850_INIT   0xFFu
#define CRC8_J1850_XOROUT 0xFFu

/* Raw register update (no init / no final xor), for streaming use. */
uint8_t crc8_j1850_update(uint8_t crc, const uint8_t *data, uint16_t len);
/* Complete CRC over a buffer. */
uint8_t crc8_j1850(const uint8_t *data, uint16_t len);

#ifdef __cplusplus
}
#endif
#endif
