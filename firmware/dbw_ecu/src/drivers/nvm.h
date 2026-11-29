/* nvm.h - EEPROM access. Writes are non-blocking: one byte per nvm_step()
 * call (one per 10 ms tick). An EEPROM byte write takes ~3.3 ms, so it is
 * finished before the next tick and the scheduler never blocks on it. */
#ifndef DBW_NVM_H
#define DBW_NVM_H

#include <stdint.h>

void nvm_read(uint16_t addr, uint8_t *dst, uint16_t len);
bool nvm_write_start(uint16_t addr, const uint8_t *src, uint16_t len); /* src must stay valid */
bool nvm_busy(void);
void nvm_step(void);

#endif
