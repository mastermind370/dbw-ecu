// ecu_sim: runs the real firmware (src/app, src/drivers, src/logic) on the
// host against mocked hardware, exposed on a virtual serial port (pty) so the
// Mac tools can be tested without the board.
//
//   ./build/host/ecu_sim --pty /tmp/dbw-ecu-sim     # then: monitor.py --port /tmp/dbw-ecu-sim
//   ./build/host/ecu_sim --duration 3               # frames to stdout (binary)
// Options: --pedal <0..1000|sweep>  --fault <0..3>  --micros-offset <u32>
//          --eeprom <file>  --lcd-dump <file>  --duration <s>
//          --seed-cal   store the default pedal calibration if EEPROM has none
// In --pty mode, stdin takes simulator commands, one per line:
//   p<0..1000> physical pedal (p-1 = sweep), f<0..3> wiring fault
//   (1 A0 open, 2 A1 open, 3 A1 short to 5 V), b/s/c<0|1> brake/SET/CANCEL
//
// Resets: the firmware runs in a child process. A watchdog time-out or a
// software reset ends the child with SIM_EXIT_RESET and the parent starts a
// fresh one (all static state re-initialised, like a real reset), while
// EEPROM and .noinit RAM live in shared memory and survive, like on the chip.
#include "Arduino.h"
#include "LiquidCrystal.h"
#include "Servo.h"
#include "EEPROM.h"
#include "sim_hw.h"
#include "../../firmware/dbw_ecu/src/app/app.h"
#include "../../firmware/dbw_ecu/src/logic/cal_record.h"
#include "../../firmware/dbw_ecu/src/params.h"

#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

static volatile sig_atomic_t s_stop;
static volatile pid_t s_child;

static void on_signal_parent(int)
{
    s_stop = 1;
    if (s_child > 0) kill(s_child, SIGTERM);
}
static void on_signal_child(int) { s_stop = 1; }

static void usage(void)
{
    fprintf(stderr, "usage: ecu_sim [--pty LINK] [--duration S] [--pedal PM|sweep] [--fault N]\n"
                    "               [--micros-offset U32] [--eeprom FILE] [--lcd-dump FILE]\n");
}

static int open_pty(const char *link)
{
    int m = posix_openpt(O_RDWR | O_NOCTTY);
    if (m < 0 || grantpt(m) != 0 || unlockpt(m) != 0) { perror("pty"); exit(1); }
    const char *slave = ptsname(m);
    // Keep one slave fd open: raw mode (no echo) and no EIO when clients close.
    int s = open(slave, O_RDWR | O_NOCTTY);
    if (s < 0) { perror("open slave"); exit(1); }
    struct termios t;
    tcgetattr(s, &t);
    cfmakeraw(&t);
    tcsetattr(s, TCSANOW, &t);
    fcntl(m, F_SETFL, fcntl(m, F_GETFL) | O_NONBLOCK);
    unlink(link);
    if (symlink(slave, link) != 0) { perror("symlink"); exit(1); }
    fprintf(stderr, "ecu_sim: virtual serial port %s -> %s\n", link, slave);
    return m;
}

static void run_firmware(bool pty, double duration, uint32_t moff, const char *lcd_dump)
{
    signal(SIGINT, on_signal_child);
    signal(SIGTERM, on_signal_child);
    sim_clock_init(moff);
    app_setup();
    char cmd[64];
    int cmd_len = 0;
    while (!s_stop) {
        app_loop();
        if (pty) {
            char ch;
            while (read(0, &ch, 1) == 1) {
                if (ch == '\n') { cmd[cmd_len] = 0; if (cmd_len) apply_simcmd(cmd); cmd_len = 0; }
                else if (cmd_len < 63) cmd[cmd_len++] = ch;
            }
        }
        if (duration > 0.0 && millis() >= (unsigned long)(duration * 1000.0)) break;
        struct timespec ts = {0, 100000};  // 100 us: don't burn a whole CPU core
        nanosleep(&ts, NULL);
    }
    if (lcd_dump) {
        char r0[17], r1[17];
        sim_lcd_get(r0, r1);
        FILE *f = fopen(lcd_dump, "w");
        if (f) {
            fprintf(f, "%s\n%s\nservo_us=%d\nmil=%u\nrx_dropped=%lu\nresets=%lu\n", r0, r1,
                    sim_servo_us(), sim_pin_out(A2), sim_rx_dropped(), g_shared->resets);
            fclose(f);
        }
    }
    _exit(0);
}

int main(int argc, char **argv)
{
    const char *pty_link = NULL, *lcd_dump = NULL, *eeprom = NULL;
    double duration = 0.0;
    uint32_t moff = 0;
    bool seed_cal = false;
    sim_shared_init();
    for (int i = 1; i < argc; i++) {
        const char *a = argv[i];
        const char *v = (i + 1 < argc) ? argv[i + 1] : NULL;
        if (!strcmp(a, "--pty") && v) { pty_link = v; i++; }
        else if (!strcmp(a, "--duration") && v) { duration = atof(v); i++; }
        else if (!strcmp(a, "--pedal") && v) { g_sim.pedal_pm = strcmp(v, "sweep") ? atoi(v) : -1; i++; }
        else if (!strcmp(a, "--fault") && v) { g_sim.fault = atoi(v); i++; }
        else if (!strcmp(a, "--micros-offset") && v) { moff = (uint32_t)strtoul(v, NULL, 0); i++; }
        else if (!strcmp(a, "--eeprom") && v) { eeprom = v; i++; }
        else if (!strcmp(a, "--lcd-dump") && v) { lcd_dump = v; i++; }
        else if (!strcmp(a, "--seed-cal")) { seed_cal = true; }
        else { usage(); return 2; }
    }
    if (eeprom) sim_eeprom_load(eeprom);
    if (seed_cal) {
        pedal_cal_t c, def = {{CAL_DEF_T1_REST, CAL_DEF_T1_FULL}, {CAL_DEF_T2_REST, CAL_DEF_T2_FULL}};
        if (cal_record_decode(&g_shared->ee[EE_ADDR_CAL], &c) != CAL_REC_OK) {
            cal_record_encode(&def, &g_shared->ee[EE_ADDR_CAL]);
            sim_eeprom_save();
        }
    }

    if (pty_link) {
        int m = open_pty(pty_link);
        g_sim.serial_fd_in = m;
        g_sim.serial_fd_out = m;
        fcntl(0, F_SETFL, fcntl(0, F_GETFL) | O_NONBLOCK);   // stdin: sim commands
    } else {
        fcntl(0, F_SETFL, fcntl(0, F_GETFL) | O_NONBLOCK);
        g_sim.serial_fd_in = 0;
        g_sim.serial_fd_out = 1;
    }

    signal(SIGINT, on_signal_parent);
    signal(SIGTERM, on_signal_parent);
    int rc = 0;
    while (!s_stop) {
        pid_t pid = fork();
        if (pid < 0) { perror("fork"); rc = 1; break; }
        if (pid == 0) run_firmware(pty_link != NULL, duration, moff, lcd_dump);
        s_child = pid;
        int status = 0;
        while (waitpid(pid, &status, 0) < 0 && errno == EINTR) { }
        s_child = 0;
        if (!s_stop && WIFEXITED(status) && WEXITSTATUS(status) == SIM_EXIT_RESET) {
            g_shared->resets++;
            fprintf(stderr, "ecu_sim: ECU reset #%lu\n", g_shared->resets);
            continue;                                          // reboot the ECU
        }
        rc = WIFEXITED(status) ? WEXITSTATUS(status) : 0;
        break;
    }
    if (pty_link) unlink(pty_link);
    return rc;
}
