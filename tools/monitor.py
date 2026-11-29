#!/usr/bin/env python3
"""DBW-ECU monitor (talks the Stage 2 frame protocol).

  python tools/monitor.py live                       # live pedal / ECU state view
  python tools/monitor.py measure --duration 60      # scheduler timing -> JSON (no car running)
  python tools/monitor.py calibrate                  # two-point pedal calibration
  python tools/monitor.py info                       # firmware + calibration info
Port: --port /dev/cu.usbmodemXXXX (default: auto-detect)
"""
from __future__ import annotations

import argparse
import datetime as _dt
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from link import ID_ECU_STATUS, ID_ECU_TRQ, TF_PEDAL_FAULT, unpack_ecu_trq  # noqa: E402
from protocol import CAL_ERRORS, Ecu  # noqa: E402
from serial_port import find_port  # noqa: E402


def resolve_port(arg: str | None) -> str:
    port = arg or find_port()
    if not port:
        sys.exit("No serial port found. Plug in the UNO and run: arduino-cli board list")
    return port


def write_json(path: str, data: dict) -> None:
    d = os.path.dirname(path)
    if d:
        os.makedirs(d, exist_ok=True)
    with open(path, "w") as f:
        json.dump(data, f, indent=2)
    print("saved %s" % path)


def now_iso() -> str:
    return _dt.datetime.now().isoformat(timespec="seconds")


def print_timing(r: dict) -> None:
    s = r.get("scheduler", {})
    print("%-6s %8s %8s %8s %6s" % ("task", "runs", "avg_us", "max_us", "viol"))
    for t in r["tasks"]:
        print("%-6s %8d %8d %8d %6d" % (t["name"], t["runs"], t["avg_us"], t["max_us"], t["budget_viol"]))
    if s:
        print("ticks %s | busy avg %s us, max %s us (CPU %s%% avg, %s%% max)" % (
            s["ticks"], s["busy_avg_us"], s["busy_max_us"], s["cpu_load_avg_pct"], s["cpu_load_max_pct"]))
        print("release jitter avg %s us, max %s us | period %s..%s us (p-p %s us)" % (
            s["release_jitter_avg_us"], s["release_jitter_max_us"], s["period_min_us"],
            s["period_max_us"], s["period_jitter_pp_us"]))
        print("missed releases %s, overruns %s | min free RAM %s B | ECU tx drops %s" % (
            s["missed_releases"], s["overruns"], r.get("ram_free_min_bytes"), r.get("tx_drops")))


# ---- commands ---------------------------------------------------------------
def cmd_live(ecu: Ecu, _args) -> int:
    print("live view - Ctrl+C to quit (car model not running: speed shows invalid)")
    last = [0.0]

    def on_frame(item):
        _, fid, d = item
        if fid == ID_ECU_TRQ and time.monotonic() - last[0] > 0.2:
            last[0] = time.monotonic()
            m = unpack_ecu_trq(d)
            p = ecu.stats.pedal or {}
            print("raw1=%4s raw2=%4s P1=%5.1f%% P2=%5.1f%%  torque=%5d Nm  cruise=%-8s %s" % (
                p.get("raw1"), p.get("raw2"), p.get("pm1", 0) / 10.0, p.get("pm2", 0) / 10.0,
                m["torque_nm"], m["cruise"], "PEDAL FAULT" if m["flags"] & TF_PEDAL_FAULT else ""))
        elif fid == ID_ECU_STATUS:
            pass

    try:
        while True:
            ecu.pump(1.0, on_frame)
    except KeyboardInterrupt:
        print()
    return 0


def cmd_measure(ecu: Ecu, args) -> int:
    print("resetting stats, then measuring for %.0f s ..." % args.duration)
    if ecu.diag("r") is None:
        print("ERROR: no reply to reset command")
        return 1
    t0 = time.monotonic()
    while time.monotonic() - t0 < args.duration:
        ecu.pump(min(10.0, args.duration - (time.monotonic() - t0)))
        print("  %3.0f s ..." % (time.monotonic() - t0))
    if not ecu.collect_stats():
        print("ERROR: incomplete statistics")
        return 1
    res = {"stage": 3, "kind": "scheduler_timing_idle", "timestamp": now_iso(), "port": ecu.port_name,
           "target": "simulated ECU (host) - NOT valid for results" if args.sim else "ELEGOO UNO R3 (ATmega328P @16 MHz)",
           "requested_duration_s": args.duration, "timer_resolution_us": 4, **ecu.stats.summary()}
    print("\n=== timing (%s) ===" % res["target"])
    print_timing(res)
    write_json(args.out, res)
    return 0


def run_calibration(ecu: Ecu, prompt) -> dict:
    got = {}
    for point, text in (("L", "RELEASE the pedal: turn the pot fully to the REST end"),
                        ("H", "PRESS the pedal fully: turn the pot fully to the other end")):
        prompt(point, text)
        r = ecu.diag(point, timeout=3.0)
        if r is None:
            raise RuntimeError("no capture reply for %s" % point)
        print("  captured %s: track1=%d track2=%d (%s)" % (point, r["avg1"], r["avg2"],
                                                       "OK" if r["stable"] else "UNSTABLE"))
        if not r["stable"]:
            raise RuntimeError("pedal moved during capture - hold it still and retry")
        got[point] = r
    w = ecu.diag("W", timeout=3.0)
    if w is None or w["status"] != 0:
        raise RuntimeError("calibration rejected: %s" % (CAL_ERRORS.get(w["status"], w["status"]) if w else "no reply"))
    info = ecu.info()
    span1 = got["H"]["avg1"] - got["L"]["avg1"]
    span2 = got["H"]["avg2"] - got["L"]["avg2"]
    v = lambda c: round(c * 5.0 / 1023, 3)  # noqa: E731
    return {"stage": 3, "kind": "pedal_calibration", "timestamp": now_iso(),
            "t1_rest": got["L"]["avg1"], "t1_full": got["H"]["avg1"],
            "t2_rest": got["L"]["avg2"], "t2_full": got["H"]["avg2"],
            "t1_rest_V": v(got["L"]["avg1"]), "t1_full_V": v(got["H"]["avg1"]),
            "t2_rest_V": v(got["L"]["avg2"]), "t2_full_V": v(got["H"]["avg2"]),
            "track2_to_track1_ratio": round(span2 / span1, 3) if span1 else None,
            "stored": info}


def cmd_calibrate(ecu: Ecu, args) -> int:
    try:
        res = run_calibration(ecu, lambda _p, text: input("%s, then press Enter..." % text))
    except RuntimeError as e:
        print("CALIBRATION FAILED: %s" % e)
        return 1
    print("calibration stored in EEPROM: ratio track2/track1 = %s" % res["track2_to_track1_ratio"])
    try:
        ecu.clear_dtcs()    # P062F (no calibration) is latched until cleared
        print("DTCs cleared")
    except Exception as e:  # noqa: BLE001
        print("note: could not clear DTCs (%s) - run `make dtc-clear`" % e)
    write_json(args.out, res)
    return 0


def cmd_info(ecu: Ecu, _args) -> int:
    print("boot:", ecu.boot)
    r = ecu.info()
    print("info:", r)
    return 0 if r else 1


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=None)
    ap.add_argument("--boot-wait", type=float, default=3.0)
    ap.add_argument("--sim", action="store_true", help="mark results as simulator output")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("live")
    m = sub.add_parser("measure")
    m.add_argument("--duration", type=float, default=60.0)
    m.add_argument("--out", default="results/stage3_timing_idle.json")
    c = sub.add_parser("calibrate")
    c.add_argument("--out", default="results/stage3_calibration.json")
    sub.add_parser("info")
    args = ap.parse_args(argv)

    port = resolve_port(args.port)
    print("port: %s" % port)
    ecu = Ecu(port, args.boot_wait)
    try:
        return {"live": cmd_live, "measure": cmd_measure,
                "calibrate": cmd_calibrate, "info": cmd_info}[args.cmd](ecu, args)
    finally:
        ecu.close()


if __name__ == "__main__":
    sys.exit(main())
