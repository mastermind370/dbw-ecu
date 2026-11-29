#ifndef HOST_SIM_EEPROM_H
#define HOST_SIM_EEPROM_H

#include <stdint.h>

class EEPROMClass {
public:
    uint8_t read(int idx);
    void update(int idx, uint8_t val);
    uint16_t length(void) { return 1024; }
};
extern EEPROMClass EEPROM;

// Simulator: optional backing file (persists across runs like real EEPROM).
void sim_eeprom_load(const char *path);
void sim_eeprom_save(void);

#endif
