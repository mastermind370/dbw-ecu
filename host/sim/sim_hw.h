#ifndef HOST_SIM_HW_H
#define HOST_SIM_HW_H

#include <stdint.h>

// Simulated pedal and wiring faults. Set via CLI or "~" commands on serial.
struct SimState {
    int pedal_pm;        // 0..1000 fixed position, or -1 = sine sweep
    int fault;           // 0 none, 1 A0 open, 2 A1 open, 3 A1 short to 5V
    bool brake, set, cancel;
    int serial_fd_in;    // -1 = none
    int serial_fd_out;
    uint32_t micros_offset;
};
// Lives in memory shared across simulated resets (parent + firmware child).
struct SimShared {
    SimState st;
    uint8_t  ee[1024];      // EEPROM
    uint8_t  noinit[16];    // .noinit RAM (survives resets, zero at "power-on")
    char     ee_path[512];  // optional persistence file
    unsigned long resets;
};
extern SimShared *g_shared;
#define g_sim (g_shared->st)
#define SIM_EXIT_RESET 42

void sim_shared_init(void);

void sim_clock_init(uint32_t micros_offset);
uint8_t sim_pin_out(uint8_t pin);  // last digitalWrite value
void apply_simcmd(const char *cmd); // p<pm> f<n> b<0|1> s<0|1> c<0|1>
unsigned long sim_rx_dropped(void);

#endif
