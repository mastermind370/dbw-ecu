#!/usr/bin/env python3
"""UDS diagnostic tester for the DBW-ECU (ISO 14229 subset over ISO-TP).

  python tools/diag.py dtc                 # 0x19 02: all DTCs with status != 0 ... (mask 0xFF)
  python tools/diag.py dtc --confirmed     # only confirmed (mask 0x08)
  python tools/diag.py snapshot P2122      # 0x19 04: freeze frame
  python tools/diag.py clear               # 0x14 FFFFFF (vehicle stopped, pedal released)
  python tools/diag.py state               # 0x22 FD00: safety state, failed/latched faults
  python tools/diag.py version             # 0x22 F189
  python tools/diag.py reset               # 0x11 01 (software reset via the watchdog)
Note: on the UNO, opening the serial port resets the board (USB DTR), which
starts a new operation cycle. Stored DTCs survive in EEPROM.
"""
from __future__ import annotations

import argparse
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from protocol import Ecu, UdsError  # noqa: E402
from serial_port import find_port  # noqa: E402


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=None)
    ap.add_argument("--boot-wait", type=float, default=3.0)
    ap.add_argument("--json", action="store_true", help="machine-readable output")
    sub = ap.add_subparsers(dest="cmd", required=True)
    d = sub.add_parser("dtc")
    d.add_argument("--confirmed", action="store_true")
    s = sub.add_parser("snapshot")
    s.add_argument("code")
    for name in ("clear", "state", "version", "reset"):
        sub.add_parser(name)
    a = ap.parse_args(argv)

    port = a.port or find_port()
    if not port:
        sys.exit("No serial port found. Plug in the UNO and run: arduino-cli board list")
    ecu = Ecu(port, a.boot_wait)
    try:
        if ecu.boot:
            print("ECU boot: version %s, reset reason %s, consecutive watchdog resets %s, calibration %s" % (
                ecu.boot["version"], ecu.boot["reset_reason"], ecu.boot["wdt_count"], ecu.boot["cal"]))
        if a.cmd == "dtc":
            dtcs = [x for x in ecu.read_dtcs(0x08 if a.confirmed else 0xFF)
                    if x["status"] & 0xAF]   # hide "not tested / never failed" entries
            if a.json:
                print(json.dumps(dtcs, indent=2))
            elif not dtcs:
                print("no DTCs stored")
            for x in dtcs:
                print("%s  status 0x%02X %-34s %s" % (x["code"], x["status"], " ".join(x["bits"]), x["text"]))
        elif a.cmd == "snapshot":
            r = ecu.snapshot(a.code.upper())
            print(json.dumps(r, indent=2))
        elif a.cmd == "clear":
            ecu.clear_dtcs()
            print("DTCs cleared (0x54)")
        elif a.cmd == "state":
            print(json.dumps(ecu.safety_state(), indent=2))
        elif a.cmd == "version":
            print(ecu.sw_version())
        elif a.cmd == "reset":
            ecu.ecu_reset()
            b = ecu.wait_boot(3.0)
            print("ECU reset, rebooted: %s" % b)
        return 0
    except UdsError as e:
        print("ERROR: %s" % e)
        return 1
    except TimeoutError as e:
        print("ERROR: %s" % e)
        return 1
    finally:
        ecu.close()


if __name__ == "__main__":
    sys.exit(main())
