// Host implementations of the mocked Arduino API.
#include "Arduino.h"
#include "LiquidCrystal.h"
#include "Servo.h"
#include "EEPROM.h"
#include "sim_hw.h"

#include <errno.h>
#include <math.h>
#include <signal.h>
#include <sys/mman.h>
#include <sys/time.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

SimShared *g_shared;
HardwareSerial Serial;

void sim_shared_init(void)
{
    void *p = mmap(NULL, sizeof(SimShared), PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANON, -1, 0);
    if (p == MAP_FAILED) { perror("mmap"); exit(1); }
    g_shared = (SimShared *)p;
    memset(g_shared, 0, sizeof *g_shared);
    SimState init = {-1, 0, false, false, false, -1, 1, 0};
    g_shared->st = init;
    memset(g_shared->ee, 0xFF, sizeof g_shared->ee);
}

// ---- watchdog (child process) -------------------------------------------------
static volatile int s_wdt_ms;              // 0 = disabled
static volatile uint64_t s_wdt_kick_us;
static void (*volatile s_prewarn)(void);
static volatile int s_prewarned;

static uint64_t elapsed_us(void);
static void on_alarm(int)
{
    if (s_wdt_ms <= 0) return;
    uint64_t dt = elapsed_us() - s_wdt_kick_us;
    if (dt >= (uint64_t)s_wdt_ms * 2000ULL) _exit(SIM_EXIT_RESET);       // second time-out: reset
    if (dt >= (uint64_t)s_wdt_ms * 1000ULL && !s_prewarned) {             // first: pre-warning ISR
        s_prewarned = 1;
        if (s_prewarn) s_prewarn();
    }
}

extern "C" uint8_t *sim_noinit(void) { return g_shared->noinit; }
extern "C" void sim_wdt_start(uint16_t ms, void (*prewarn)(void))
{
    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_handler = on_alarm;
    sa.sa_flags = SA_RESTART;
    sigaction(SIGALRM, &sa, NULL);
    s_prewarn = prewarn;
    s_wdt_kick_us = elapsed_us();
    s_prewarned = 0;
    s_wdt_ms = ms;
    struct itimerval it = {{0, 2000}, {0, 2000}};   // check every 2 ms
    setitimer(ITIMER_REAL, &it, NULL);
}
extern "C" void sim_wdt_kick(void) { s_wdt_kick_us = elapsed_us(); s_prewarned = 0; }
extern "C" void sim_reset_now(void) { _exit(SIM_EXIT_RESET); }
EEPROMClass EEPROM;

static struct timespec s_t0;
static uint8_t s_pin_out[20];

void sim_uart_service(void);
static uint64_t elapsed_us(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)(t.tv_sec - s_t0.tv_sec) * 1000000ULL +
           (uint64_t)((t.tv_nsec - s_t0.tv_nsec) / 1000);
}

void sim_clock_init(uint32_t micros_offset)
{
    clock_gettime(CLOCK_MONOTONIC, &s_t0);
    g_sim.micros_offset = micros_offset;
}

unsigned long micros(void) { sim_uart_service(); return (unsigned long)(uint32_t)(elapsed_us() + g_sim.micros_offset); }
unsigned long millis(void) { return (unsigned long)(uint32_t)(elapsed_us() / 1000ULL); }
void delay(unsigned long ms) { usleep((useconds_t)(ms * 1000UL)); }
void delayMicroseconds(unsigned int us) { usleep(us); }

void pinMode(uint8_t, uint8_t) {}
void digitalWrite(uint8_t pin, uint8_t val) { if (pin < 20) s_pin_out[pin] = val; }
uint8_t sim_pin_out(uint8_t pin) { return pin < 20 ? s_pin_out[pin] : 0; }

int digitalRead(uint8_t pin)
{
    if (pin == 2) return g_sim.brake ? LOW : HIGH;
    if (pin == 3) return g_sim.set ? LOW : HIGH;
    if (pin == 4) return g_sim.cancel ? LOW : HIGH;
    return HIGH;
}

// Electrical model of the pedal: 5V-1k-pot(10k)-1k-GND, so the wiper spans
// 1/12..11/12 of 5 V. Track 2 is a 10k/10k divider of the wiper (~0.49 with
// loading). Small deterministic "noise" of +-1 count.
int analogRead(uint8_t pin)
{
    double pos;
    if (g_sim.pedal_pm >= 0) {
        pos = g_sim.pedal_pm / 1000.0;
    } else {
        double t = (double)elapsed_us() / 1e6;
        pos = 0.5 - 0.5 * cos(2.0 * 3.14159265358979 * t / 8.0);  // 8 s sweep
    }
    double frac = (1.0 + 10.0 * pos) / 12.0;
    int noise = (int)((elapsed_us() / 997) % 3) - 1;
    int raw1 = (int)lround(frac * 1023.0) + noise;
    int raw2 = (int)lround(frac * 1023.0 * 0.49) + noise;
    if (raw1 < 0) raw1 = 0;
    if (raw2 < 0) raw2 = 0;
    if (pin == A0) {
        return g_sim.fault == 1 ? 0 : raw1;
    }
    if (pin == A1) {
        if (g_sim.fault == 2) return 0;
        if (g_sim.fault == 3) return 1023;
        return raw2;
    }
    return 0;
}

// ---- Serial ---------------------------------------------------------------
// Emulates the UNO's 64-byte UART RX ring: bytes are moved from the host fd
// into the ring whenever the firmware touches the clock or Serial (the real
// UART ISR runs continuously, so this is pessimistic). Bytes that don't fit
// are dropped and counted, exactly like a real RX overflow.
#define SIM_RX_RING 64
static uint8_t s_ring[SIM_RX_RING];
static int s_rhead, s_rcount;
static unsigned long s_rx_dropped;

void apply_simcmd(const char *c)
{
    int v = atoi(c + 1);
    switch (c[0]) {
    case 'p': g_sim.pedal_pm = v; break;   // p<0..1000> or p-1 sweep (physical pedal)
    case 'f': g_sim.fault = v; break;      // f0..3
    case 'b': g_sim.brake = v != 0; break; // physical buttons
    case 's': g_sim.set = v != 0; break;
    case 'c': g_sim.cancel = v != 0; break;
    default: break;
    }
}

void sim_uart_service(void)
{
    uint8_t tmp[256];
    if (g_sim.serial_fd_in < 0) return;
    for (;;) {
        ssize_t r = ::read(g_sim.serial_fd_in, tmp, sizeof tmp);
        if (r <= 0) return;
        for (ssize_t i = 0; i < r; i++) {
            if (s_rcount >= SIM_RX_RING) { s_rx_dropped++; continue; }
            s_ring[(s_rhead + s_rcount) % SIM_RX_RING] = tmp[i];
            s_rcount++;
        }
        if (r < (ssize_t)sizeof tmp) return;
    }
}
unsigned long sim_rx_dropped(void) { return s_rx_dropped; }

void HardwareSerial::begin(unsigned long) {}
int HardwareSerial::available(void)
{
    sim_uart_service();
    return s_rcount;
}
int HardwareSerial::read(void)
{
    if (s_rcount == 0) sim_uart_service();
    if (s_rcount == 0) return -1;
    int b = s_ring[s_rhead];
    s_rhead = (s_rhead + 1) % SIM_RX_RING;
    s_rcount--;
    return b;
}
int HardwareSerial::availableForWrite(void) { return 63; }
size_t HardwareSerial::write(uint8_t b) { return write(&b, 1); }
size_t HardwareSerial::write(const uint8_t *buf, size_t n)
{
    if (g_sim.serial_fd_out < 0) return n;
    ssize_t r = ::write(g_sim.serial_fd_out, buf, n);  // non-blocking; drop if full
    return r < 0 ? 0 : (size_t)r;
}
size_t HardwareSerial::print(const char *s) { return write((const uint8_t *)s, strlen(s)); }

// ---- LCD (HD44780 DDRAM model) -------------------------------------------
static char s_ddram[128];
static uint8_t s_ac;
static unsigned long s_lcd_ops;

LiquidCrystal::LiquidCrystal(uint8_t, uint8_t, uint8_t, uint8_t, uint8_t, uint8_t) {}
void LiquidCrystal::begin(uint8_t, uint8_t) { clear(); }
void LiquidCrystal::clear(void) { memset(s_ddram, ' ', sizeof s_ddram); s_ac = 0; s_lcd_ops++; }
void LiquidCrystal::setCursor(uint8_t col, uint8_t row) { s_ac = (uint8_t)((row ? 0x40 : 0x00) + col); s_lcd_ops++; }
size_t LiquidCrystal::write(uint8_t c) { s_ddram[s_ac & 0x7F] = (char)c; s_ac = (uint8_t)((s_ac + 1) & 0x7F); s_lcd_ops++; return 1; }
void sim_lcd_get(char r0[17], char r1[17])
{
    memcpy(r0, &s_ddram[0x00], 16); r0[16] = '\0';
    memcpy(r1, &s_ddram[0x40], 16); r1[16] = '\0';
}
unsigned long sim_lcd_ops(void) { return s_lcd_ops; }

// ---- Servo ----------------------------------------------------------------
static int s_servo_us = 1500;
uint8_t Servo::attach(int) { return 0; }
void Servo::writeMicroseconds(int us) { s_servo_us = us; }
int sim_servo_us(void) { return s_servo_us; }

// ---- EEPROM (shared, so it survives simulated resets) -------------------------
uint8_t EEPROMClass::read(int idx) { return g_shared->ee[idx & 1023]; }
void EEPROMClass::update(int idx, uint8_t v)
{
    if (g_shared->ee[idx & 1023] == v) return;
    g_shared->ee[idx & 1023] = v;
    sim_eeprom_save();
}
void sim_eeprom_load(const char *path)
{
    snprintf(g_shared->ee_path, sizeof g_shared->ee_path, "%s", path);
    FILE *f = fopen(path, "rb");
    if (f) { size_t r = fread(g_shared->ee, 1, sizeof g_shared->ee, f); (void)r; fclose(f); }
}
void sim_eeprom_save(void)
{
    if (!g_shared->ee_path[0]) return;
    FILE *f = fopen(g_shared->ee_path, "wb");
    if (f) { fwrite(g_shared->ee, 1, sizeof g_shared->ee, f); fclose(f); }
}
