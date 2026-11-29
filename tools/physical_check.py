#!/usr/bin/env python3
"""Stage 4 manual physical-fault checklist with timed detection (real UNO only).

The car model runs (stationary), no HIL injection: the ECU uses the real pot and
buttons. For each step you create the fault on the breadboard; the script
timestamps the first ECU frame showing the raw fault (100 Hz status frames) and
the first frame showing the reaction, so detection time is measured by the ECU's
own sampling, independent of how fast you are.
  python tools/physical_check.py
"""
from __future__ import annotations

import argparse
import datetime as _dt
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bench import Bench, save_json  # noqa: E402
from link import SF_BRAKE_PHYS, SF_T1_OOR, SF_T2_OOR  # noqa: E402
from protocol import Ecu  # noqa: E402
from serial_port import find_port  # noqa: E402

STEPS = [
    ("PHY-1", "Pedal at REST. Unplug the A0 wire (track 1) from the UNO", "Plug A0 back in", SF_T1_OOR,
     "DEGRADED", "P2122", 100),
    ("PHY-2", "Pedal at REST. Unplug the A1 wire (track 2) from the UNO", "Plug A1 back in", SF_T2_OOR,
     "DEGRADED", "P2127", 100),
    ("PHY-3", "Connect A1 to 5V with a jumper wire (short to supply)", "Remove the jumper", SF_T2_OOR,
     "DEGRADED", "P2128", 100),
    ("PHY-4", "Turn the pedal pot to ~50 %, then press and hold BRAKE (D2)",
     "Release brake, return pedal to rest", SF_BRAKE_PHYS, "BTO", "P2299", 100),
]


def clear(ecu, bench):
    bench.apply(set_speed_kmh=0.0, mark=False)
    time.sleep(0.5)
    for _ in range(5):
        try:
            ecu.clear_dtcs()
            time.sleep(0.3)
            if ecu.safety_state()["state"] == "NORMAL":
                return True
        except Exception:  # noqa: BLE001
            pass
        time.sleep(0.5)
    return False


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port")
    ap.add_argument("--out", default="results/stage4_physical.json")
    a = ap.parse_args(argv)
    port = a.port or find_port()
    if not port:
        sys.exit("No serial port found")
    ecu = Ecu(port, 3.0)
    bench = Bench(ecu)
    bench.start(0.0, driver=None)            # physical inputs, car model running
    out = []
    try:
        time.sleep(1.0)
        input("Pedal pot at REST, no buttons pressed. Press Enter to start...")
        if not clear(ecu, bench):
            print("ECU is not NORMAL after clearing DTCs: %s" % ecu.safety_state())
            return 1
        for sid, do, undo, onset_bit, reaction, dtc, ftti in STEPS:
            if ecu.safety_state()["state"] != "NORMAL" and not clear(ecu, bench):
                print("\n[%s] SKIPPED: ECU not NORMAL before the step: %s" % (sid, ecu.safety_state()))
                out.append({"id": sid, "pass": False, "error": "ECU not NORMAL before step"})
                continue
            print("\n[%s] %s  (waiting up to 60 s)" % (sid, do))
            bench.flush_watch()
            if reaction == "BTO":
                onset = lambda k, m: k == "st" and m["in_flags"] & onset_bit  # noqa: E731
            else:   # raw out-of-range flag, or any reaction if the raw value never left the range
                onset = lambda k, m: k == "st" and (m["in_flags"] & onset_bit or m["safety"] != "NORMAL")  # noqa: E731
            t_on = bench.wait_until(onset, 60.0)
            if t_on is None and reaction == "BTO":
                print("  brake (D2) never seen: check that the LCD shows BK when pressed (button wiring)")
            if reaction == "BTO":
                pred = lambda k, m: k == "st" and m["bto"]  # noqa: E731
            else:
                pred = lambda k, m: k == "st" and m["safety"] == reaction  # noqa: E731
            t_re = bench.wait_until(pred, 2.0, after=t_on) if t_on else None
            lat = round((t_re - t_on) * 1000.0, 1) if (t_on and t_re) else None
            time.sleep(0.3)
            dtcs = {x["code"]: x for x in ecu.read_dtcs()}
            st = ecu.safety_state()
            r = {"id": sid, "action": do, "expected_dtc": dtc, "expected_reaction": reaction,
                 "detection_ms": lat, "ftti_ms": ftti, "dtc_status": dtcs.get(dtc, {}).get("bits"),
                 "dtcs_failed": [c for c, x in dtcs.items() if x["status"] & 0x01] + (
                     [dtc] if dtc == "P2299" and dtc in dtcs and dtcs[dtc]["status"] & 0x02 else []),
                 "state": st["state"], "mil": st["mil"], "lcd_hint": "LCD should show %s" % dtc}
            if dtc != "P2299":
                try:
                    r["freeze_frame"] = ecu.snapshot(dtc).get("freeze_frame")
                except Exception as e:  # noqa: BLE001
                    r["freeze_frame_error"] = str(e)
            r["pass"] = lat is not None and lat <= ftti and bool(dtcs.get(dtc, {}).get("status", 0) & 0x02)
            out.append(r)
            print("  detection %s ms (FTTI %d ms), DTC %s %s, state %s -> %s" % (
                lat, ftti, dtc, r["dtc_status"], st["state"], "PASS" if r["pass"] else "FAIL"))
            input("  %s, then press Enter..." % undo)
            if not clear(ecu, bench):
                print("  WARNING: ECU not NORMAL after clear: %s" % ecu.safety_state())
    finally:
        bench.stop()
        ecu.close()
    res = {"stage": 4, "kind": "physical_faults", "timestamp": _dt.datetime.now().isoformat(timespec="seconds"),
           "target": "ELEGOO UNO R3 (ATmega328P @16 MHz)",
           "method": "onset = first 100 Hz status frame with the raw fault flag; detection = first frame "
                     "with the reaction (ECU-sampled, +-10 ms frame resolution)",
           "passed": sum(1 for r in out if r["pass"]), "total": len(out), "steps": out}
    save_json(a.out, res)
    print("\n%d / %d physical checks passed" % (res["passed"], res["total"]))
    return 0 if res["passed"] == res["total"] else 1


if __name__ == "__main__":
    sys.exit(main())
