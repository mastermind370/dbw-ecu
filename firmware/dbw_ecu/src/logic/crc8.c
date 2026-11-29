#include "crc8.h"

uint8_t crc8_j1850_update(uint8_t crc, const uint8_t *data, uint16_t len)
{
    uint16_t i;
    uint8_t b;
    for (i = 0u; i < len; i++) {
        crc ^= data[i];
        for (b = 0u; b < 8u; b++) {
            if (crc & 0x80u) {
                crc = (uint8_t)((uint8_t)(crc << 1) ^ 0x1Du);
            } else {
                crc = (uint8_t)(crc << 1);
            }
        }
    }
    return crc;
}

uint8_t crc8_j1850(const uint8_t *data, uint16_t len)
{
    return (uint8_t)(crc8_j1850_update(CRC8_J1850_INIT, data, len) ^ CRC8_J1850_XOROUT);
}
