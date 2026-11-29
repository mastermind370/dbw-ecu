# Resume bullets (generated from measured results)

- Built a drive-by-wire throttle and cruise-control ECU in C/C++ on an 8-bit ATmega328P (78 % flash, 75 % RAM) with a 10 ms cooperative scheduler; worst-case tick 3736 µs (37.36 % CPU), max release jitter 20 µs.
- Designed a CAN-style bus over UART with AUTOSAR E2E-style protection (CRC-8 SAE J1850 + alive counter) at 100 Hz each way; 6030 ECU frames with 0 CRC errors, 18.275 ms p99 round trip to a real-time Python vehicle model (hardware-in-the-loop).
- Wrote a 14-requirement safety concept (FTTI, detection, safe state) with dual-track pedal plausibility, brake override, bus timeout/E2E monitoring, hardware watchdog and a limp-home/safe-stop state machine; verified by 2105 automated fault injections, 105/105 detected within FTTI (worst 117.3 ms).
