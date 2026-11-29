#include <Arduino.h>
#include <EEPROM.h>
#include "nvm.h"

static const uint8_t *s_src;
static uint16_t s_addr, s_len, s_i;
static bool s_busy;

void nvm_read(uint16_t addr, uint8_t *dst, uint16_t len)
{
    uint16_t i;
    for (i = 0u; i < len; i++) {
        dst[i] = EEPROM.read((int)(addr + i));
    }
}

bool nvm_write_start(uint16_t addr, const uint8_t *src, uint16_t len)
{
    if (s_busy || len == 0u) { return false; }
    s_src = src;
    s_addr = addr;
    s_len = len;
    s_i = 0u;
    s_busy = true;
    return true;
}

bool nvm_busy(void)
{
    return s_busy;
}

void nvm_step(void)
{
    if (!s_busy) { return; }
    EEPROM.update((int)(s_addr + s_i), s_src[s_i]);  /* writes only if different */
    s_i++;
    if (s_i >= s_len) { s_busy = false; }
}
