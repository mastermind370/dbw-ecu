# DBW-ECU safety requirements

This is a student project modelled on ISO 26262 *concepts*: hazards, safety goals,
fault-tolerant time intervals, safe states, and verification by fault injection.
It is **not** an ISO 26262-compliant development: there is no hazard analysis
with ASIL ratings by a qualified team, no independent review, a single
non-safety MCU, and no tool qualification.

## Hazards and safety goals
| ID | Hazard | Safety goal |
|---|---|---|
| H1 | Unintended acceleration (torque higher than the driver requests) | SG1: never request more propulsion torque than the driver or cruise legitimately commands |
| H2 | Acceleration while braking | SG2: braking overrides the accelerator and cruise control |
| H3 | Cruise control acting on wrong or stale speed data | SG3: cruise only operates on valid, fresh, plausible vehicle speed |
| H4 | Loss of propulsion control (ECU lock-up) | SG4: a software failure leads to a defined state within a bounded time |

## Safe states
| State | Behaviour | Entered by | Left by |
|---|---|---|---|
| NORMAL | full function | – | – |
| DEGRADED (limp home) | wheel torque ≤ 400 Nm, cruise unavailable, MIL on, 3 beeps | any single fault below | latched faults: power cycle / reset, or UDS 0x14 at standstill. Recoverable faults: fault healed **and** pedal released (< 5 %) so torque cannot jump |
| SAFE_STOP | pedal ignored, torque ≤ 0 Nm (engine braking only), throttle closed, cruise off, MIL blinking, buzzer 3 s | both pedal tracks lost, or ≥ 2 consecutive watchdog resets | power cycle / reset, or UDS 0x14 at standstill with pedal released |

## Requirements
FTTI = fault-tolerant time interval: maximum time from the fault occurring to
the safe reaction being in effect. Measured latencies (`make safety`) are taken on
the Mac (bench sends the faulty input → bench receives the ECU frame showing the
reaction). They include serial transport both ways, so they are an upper bound.

| ID | Requirement | FTTI | Detection mechanism | Reaction / safe state | DTC | Verified by |
|---|---|---|---|---|---|---|
| SR-01 | An open or short on APP track 1 shall not cause unintended torque | 100 ms | raw ADC outside 40–983 counts; sample substituted immediately, fault qualified after 3 consecutive samples (30 ms) | DEGRADED, track 2 only | P2122 / P2123 | SR-01a/b; unit `test_safety` |
| SR-02 | Same for APP track 2 | 100 ms | raw outside 20–520 counts, 30 ms | DEGRADED, track 1 only | P2127 / P2128 | SR-02a/b |
| SR-03 | Disagreeing pedal tracks shall not cause unintended torque | 200 ms | \|track1 − track2\| > 10 % for 10 consecutive samples (100 ms); the lower track is always used | DEGRADED, lower of both tracks | P2138 | SR-03 |
| SR-04 | Loss of both pedal tracks shall remove propulsion | 100 ms | both tracks qualified out of range | SAFE_STOP (latched) | P2122/3 + P2127/8 | SR-04 |
| SR-05 | Brake shall override the accelerator | 100 ms | debounced brake (30 ms) AND pedal > 10 % for 2 samples | pedal forced to 0 (coast torque) until released < 5 %; event logged, no MIL | P2299 | SR-05 |
| SR-06 | Brake shall cancel cruise control | 100 ms | debounced brake | cruise → STANDBY | – | SR-06; SIL `test_flat…` |
| SR-07 | Loss of the vehicle-speed message shall disable cruise | 200 ms | no valid VEH_Speed for > 100 ms (enabled after the first frame) | DEGRADED, cruise OFF; recovers after 1 s of valid frames + pedal released | U0121 | SR-07 (+ recovery time) |
| SR-08 | Corrupted or out-of-sequence speed data shall not be used | per frame: 0 ms; qualified: 150 ms | E2E: CRC-8 J1850 over Data ID + payload, alive counter (repeat / > 1 lost). Every bad frame is discarded; fault qualified by counter debounce (+20 per bad, −1 per good, threshold 100 = 5 bad in a row) | DEGRADED, speed unusable → cruise OFF | U0415 | SR-08a (CRC), SR-08b (counter); unit `test_e2e` |
| SR-09 | Implausible speed shall not be used | 100 ms | > 300 km/h, or change > 5 km/h per 10 ms frame (≈ 14 m/s²); frame discarded; 3 in a row qualifies | DEGRADED, cruise OFF | P0501 | SR-09 |
| SR-10 | A software lock-up shall lead to a defined state | 120 ms to reset | hardware watchdog, kicked only after a complete scheduler tick; 60 ms pre-warning ISR forces outputs safe (servo pulses off, MIL on) and records the cause in .noinit RAM; reset at 120 ms | reboot into DEGRADED (latched); ≥ 2 consecutive watchdog resets (within 10 s of each other) → SAFE_STOP | P0606 | SR-10 (hang command) |
| SR-11 | Loss of real-time behaviour shall be detected | 150 ms | scheduler tick > 10 ms or missed release; counter debounce (3 in a row) | DEGRADED (recoverable) | P0607 | SR-11 (overrun command) |
| SR-12 | Missing/corrupt calibration shall not be trusted | at start-up | calibration record magic + version + CRC-8 + range/plausibility validation | default calibration + DEGRADED (latched until a valid calibration and a DTC clear) | P062F | SR-12 (destructive, sim/test only) |
| SR-13 | Test-injection paths shall fail safe | 110 ms | HIL_Driver message E2E-protected, 100 ms timeout | injection disabled, physical inputs used | – | `test_hil_timeout_releases_injection` |
| SR-14 | The driver shall be warned of faults | 100 ms | DTC warningIndicatorRequested bit, safety state | MIL on (DEGRADED), blinking (SAFE_STOP), buzzer patterns, LCD shows DTC + "LIMP HOME"/"SAFE STOP" | – | status frame MIL bit in SR-01..04 |

## Diagnostics
* DTCs: SAE J2012 codes, ISO 14229-1 status byte (TF, TFTOC, PDTC, CDTC, TNCSLC,
  TFSLC, TNCTOC, WIR), occurrence counter, freeze frame at first occurrence
  (uptime, speed, pedal, torque, raw tracks, safety/cruise state, brake).
* Stored in EEPROM with a CRC-8 per record; writes are spread over ticks (1 byte
  per 10 ms) so they never block the scheduler; an ECU reset waits until all
  pending writes are done.
* Operation cycle = power-on/reset. Pending cleared after a fault-free tested
  cycle, MIL request cleared after 3, confirmed DTC aged out after 40.
* UDS over ISO-TP (0x7E0/0x7E8): 0x19 01/02/04/0A, 0x14 FFFFFF (only at
  standstill with the pedal released, else NRC 0x22), 0x22 F189/FD00/FD01,
  0x11 01, 0x3E.

## Known limitations
* One MCU monitors itself; no independent monitoring core/"level 3" as in an
  E-Gas concept, no external watchdog, no redundant power.
* Pedal tracks share the same pot, ADC and reference: a common-cause fault (e.g.
  the pot's wiper itself) is not detectable as a track mismatch.
* The servo has no return spring: when pulses stop it holds its position.
  A real throttle body returns to idle mechanically.
* The HIL injection message is a test hook (`HIL_INJECTION`); it would be
  removed or disabled for a production build.
* The watchdog cause is recorded by the pre-warning ISR; if a lock-up happens
  with interrupts disabled the reset still happens but is reported as EXTERNAL.
* The bus is CAN-style frames over UART, not real CAN (no arbitration,
  bit-level CRC, ACK or error confinement).
