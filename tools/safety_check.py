#!/usr/bin/env python3
"""Stage 3 safety verification: injects each fault once through the HIL bench,
measures the time from injection to the ECU's observable reaction, and checks
the DTC, its status bits and freeze frame. Results -> results/stage3_safety_check.json

  python tools/safety_check.py                # all non-destructive checks
  python tools/safety_check.py --only SR-07   # one check
Latency = (bench receives the first ECU frame showing the reaction) minus
(bench sends the first faulty frame). It includes the serial transport in both
directions, so it is an upper bound on the ECU's own detection + reaction time.
Requirement IDs refer to docs/safety_requirements.md.
"""
from __future__ import annotations

import argparse
import datetime as _dt
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bench import Bench, Fault, save_json  # noqa: E402
from link import DTCS  # noqa: E402
from protocol import Ecu, UdsError  # noqa: E402
from scenarios import Inputs  # noqa: E402
from serial_port import find_port  # noqa: E402

LIMP_T_NM = 400


class Ctx:
    def __init__(self, ecu, bench, cal):
        self.ecu, self.bench, self.cal = ecu, bench, cal

    def raw_at(self, pm):
        c = self.cal
        r1 = round(c["t1_rest"] + (c["t1_full"] - c["t1_rest"]) * pm / 1000.0)
        r2 = round(c["t2_rest"] + (c["t2_full"] - c["t2_rest"]) * pm / 1000.0)
        return int(r1), int(r2)


def raws(r1, r2, brake=False):
    return lambda t: Inputs(raw1=r1, raw2=r2, brake=brake)


def pedal(pm, brake=False, set_until=None):
    def f(t, _s={}):
        if "t0" not in _s:
            _s["t0"] = t
        dt = t - _s["t0"]
        return Inputs(pedal_pm=pm if (set_until is None or dt < set_until + 0.2) else 0, brake=brake,
                      set=(set_until is not None and 0.05 <= dt < set_until))
    return f


def baseline(cx: Ctx, v_kmh=0.0, driver=None):
    """Standstill, pedal released, no faults, DTCs cleared, ECU NORMAL."""
    b, e = cx.bench, cx.ecu
    b.apply(driver=pedal(0), fault=Fault(), set_speed_kmh=0.0, mark=False)
    time.sleep(1.3)                       # let recoverable monitors heal (1 s)
    for _ in range(3):
        try:
            e.clear_dtcs()
            break
        except (UdsError, TimeoutError):
            time.sleep(0.3)
    time.sleep(0.3)
    st = e.safety_state()
    if st["state"] != "NORMAL":
        raise RuntimeError("ECU not NORMAL after clear: %s" % st)
    if v_kmh or driver:
        b.apply(driver=driver or pedal(0), set_speed_kmh=v_kmh, mark=False)
        time.sleep(0.05)
        b.wait_speed()
        time.sleep(0.3)
    st = e.safety_state()
    if st["state"] != "NORMAL":
        raise RuntimeError("ECU not NORMAL before injection: %s" % st)
    b.flush_watch()


def measure(cx: Ctx, pred, timeout, driver="keep", fault=None):
    b = cx.bench
    b.flush_watch()
    b.apply(driver=driver, fault=fault, mark=True)
    t0 = b.wait_mark()
    t1 = b.wait_until(pred, timeout, after=t0) if t0 else None
    return t0, t1


def dtc_info(cx: Ctx, code):
    out = {"code": code}
    try:
        lst = {x["code"]: x for x in cx.ecu.read_dtcs(0xFF)}
        x = lst.get(code)
        out["status"] = "0x%02X" % x["status"] if x else None
        out["bits"] = x["bits"] if x else []
        snap = cx.ecu.snapshot(code)
        out["freeze_frame"] = snap.get("freeze_frame")
        out["others_failed"] = [c for c, y in lst.items() if c != code and y["status"] & 0x01]
    except (UdsError, TimeoutError) as e:
        out["error"] = str(e)
    return out


def result(sr, title, injected, dtc, t0, t1, ftti_ms, extra=None, cx=None, expect_bits=("TF", "CDTC")):
    lat = None if (t0 is None or t1 is None) else round((t1 - t0) * 1000.0, 1)
    r = {"id": sr, "check": title, "injected": injected, "latency_ms": lat, "ftti_ms": ftti_ms,
         "detected": t1 is not None}
    if dtc and cx:
        r["dtc"] = dtc_info(cx, dtc)
        r["dtc_ok"] = all(b in r["dtc"].get("bits", []) for b in expect_bits)
    if extra:
        r.update(extra)
    r["pass"] = bool(r["detected"] and lat is not None and lat <= ftti_ms and r.get("dtc_ok", True)
                     and all(v for k, v in r.items() if k.startswith("ok_")))
    return r


def state_is(s):
    return lambda kind, m: kind == "st" and m["safety"] == s


# ---- checks -----------------------------------------------------------------------
def chk_app_oor(cx, sr, track, high):
    r1, r2 = cx.raw_at(200)
    code = {(1, False): "P2122", (1, True): "P2123", (2, False): "P2127", (2, True): "P2128"}[(track, high)]
    bad = 1023 if high else 0
    baseline(cx, driver=raws(r1, r2))
    inj = raws(bad, r2) if track == 1 else raws(r1, bad)
    t0, t1 = measure(cx, state_is("DEGRADED"), 1.0, driver=inj)
    time.sleep(0.15)
    trq = cx.bench.latest_trq or {}
    return result(sr, "APP track %d circuit %s" % (track, "high (short to 5 V)" if high else "low (open)"),
                  "raw%d=%d" % (track, bad), code, t0, t1, 100, cx=cx,
                  extra={"reaction": "DEGRADED, other track used, torque <= %d Nm" % LIMP_T_NM,
                         "ok_torque_limited": trq.get("torque_nm", 9999) <= LIMP_T_NM,
                         "mil": (cx.bench.latest_st or {}).get("mil")})


def chk_corr(cx):
    r1, r2 = cx.raw_at(200)
    _, r2b = cx.raw_at(450)                 # track 2 says 45 %, track 1 says 20 %
    baseline(cx, driver=raws(r1, r2))
    t0, t1 = measure(cx, state_is("DEGRADED"), 1.0, driver=raws(r1, r2b))
    time.sleep(0.15)
    trq = cx.bench.latest_trq or {}
    return result("SR-03", "APP track 1/2 correlation (> 10 %)", "track2 at 45 %% vs track1 at 20 %%",
                  "P2138", t0, t1, 200, cx=cx,
                  extra={"reaction": "DEGRADED, lower track used",
                         "ok_lower_track": trq.get("pedal_pm", 9999) <= 230})


def chk_both(cx):
    r1, r2 = cx.raw_at(200)
    baseline(cx, driver=raws(r1, r2))
    t0, t1 = measure(cx, state_is("SAFE_STOP"), 1.0, driver=raws(0, 0))
    time.sleep(0.15)
    trq = cx.bench.latest_trq or {}
    return result("SR-04", "both APP tracks lost", "raw1=0, raw2=0", "P2122", t0, t1, 100, cx=cx,
                  extra={"reaction": "SAFE_STOP, torque <= 0, throttle closed",
                         "ok_no_propulsion": trq.get("torque_nm", 1) <= 0 and trq.get("throttle_pct", 1) == 0})


def chk_bto(cx):
    baseline(cx, v_kmh=50.0, driver=pedal(500))
    t0, t1 = measure(cx, lambda k, m: k == "st" and m["bto"], 1.0, driver=pedal(500, brake=True))
    time.sleep(0.1)
    trq = cx.bench.latest_trq or {}
    r = result("SR-05", "brake + accelerator (BTO)", "brake while pedal 50 %", "P2299", t0, t1, 100, cx=cx,
               expect_bits=("TF",),
               extra={"reaction": "pedal ignored (coast torque) until released, no MIL",
                      "ok_torque_cut": trq.get("torque_nm", 9999) <= 0})
    cx.bench.apply(driver=pedal(0), mark=False)
    return r


def chk_brake_cancels_cruise(cx):
    baseline(cx, v_kmh=100.0)
    cx.bench.apply(driver=pedal(280, set_until=0.2), mark=False)
    ok = cx.bench.wait_until(lambda k, m: k == "trq" and m["cruise"] in ("ACTIVE", "OVERRIDE"), 2.0)
    time.sleep(0.5)
    t0, t1 = measure(cx, lambda k, m: k == "trq" and m["cruise"] not in ("ACTIVE", "OVERRIDE"), 1.0,
                     driver=pedal(0, brake=True))
    r = result("SR-06", "brake cancels cruise", "brake pressed at 100 km/h, cruise active", None, t0, t1, 100,
               extra={"ok_cruise_was_active": ok is not None})
    cx.bench.apply(driver=pedal(0), mark=False)
    return r


def chk_speed_lost(cx):
    baseline(cx, v_kmh=60.0)
    t0, t1 = measure(cx, state_is("DEGRADED"), 1.5, fault=Fault(drop_speed=True))
    time.sleep(0.2)
    r = result("SR-07", "vehicle speed message lost", "VEH_Speed stopped", "U0121", t0, t1, 200, cx=cx)
    # recovery: frames back, pedal released -> NORMAL after >= 1 s
    t2, t3 = measure(cx, state_is("NORMAL"), 3.0, fault=Fault())
    r["recovery_ms"] = round((t3 - t2) * 1000.0, 1) if (t2 and t3) else None
    r["ok_recovered"] = t3 is not None
    r["pass"] = r["pass"] and r["ok_recovered"]
    return r


def chk_e2e(cx, kind):
    baseline(cx, v_kmh=60.0)
    f = Fault(corrupt_crc=True) if kind == "crc" else Fault(repeat_counter=True)
    t0, t1 = measure(cx, state_is("DEGRADED"), 1.5, fault=f)
    time.sleep(0.2)
    r = result("SR-08" + ("a" if kind == "crc" else "b"),
               "E2E: " + ("corrupted CRC" if kind == "crc" else "repeated alive counter"),
               "every VEH_Speed frame", "U0415", t0, t1, 150, cx=cx)
    cx.bench.apply(fault=Fault(), mark=False)
    return r


def chk_plaus(cx):
    baseline(cx, v_kmh=60.0)
    t0, t1 = measure(cx, state_is("DEGRADED"), 1.5, fault=Fault(speed_offset_kmh=40.0))
    time.sleep(0.2)
    r = result("SR-09", "implausible vehicle speed (+40 km/h jump)", "speed signal +40 km/h", "P0501",
               t0, t1, 100, cx=cx)
    cx.bench.apply(fault=Fault(), mark=False)
    return r


def chk_watchdog(cx):
    baseline(cx)
    e = cx.ecu
    t0 = e.link.send(0x7E0, b"X")         # firmware stops kicking the watchdog
    b = e.wait_boot(3.0)
    t1 = getattr(e, "boot_t", None) if b else None
    time.sleep(0.5)
    st = e.safety_state()
    r = result("SR-10", "software lock-up -> hardware watchdog", "endless loop in a task", "P0606",
               t0, t1, 1000, cx=cx,
               extra={"reaction": "reset (60 ms pre-warning ISR, 120 ms reset), reboot DEGRADED",
                      "boot": b, "ok_reason_watchdog": bool(b and b.get("reset_reason") == "WATCHDOG"),
                      "ok_degraded_after_reboot": st["state"] == "DEGRADED"})
    r["note"] = "latency = hang command sent -> boot frame received (includes reboot + setup)"
    return r


def chk_overrun(cx):
    baseline(cx)
    e = cx.ecu
    cx.bench.flush_watch()
    t0 = e.link.send(0x7E0, b"O\x05")      # next 5 ticks take 11 ms each
    t1 = cx.bench.wait_until(state_is("DEGRADED"), 1.5, after=t0)
    time.sleep(0.2)
    return result("SR-11", "scheduler overrun (tick > 10 ms)", "5 consecutive 11 ms ticks", "P0607",
                  t0, t1, 150, cx=cx)


def chk_cal(cx):
    """Destructive: erases the stored calibration (re-run `make calibrate` afterwards on the UNO)."""
    baseline(cx)
    e = cx.ecu
    e.diag("D", 3.0)
    e.ecu_reset()
    b = e.wait_boot(3.0)
    time.sleep(0.5)
    st = e.safety_state()
    r = {"id": "SR-12", "check": "calibration missing/corrupt in EEPROM", "injected": "calibration erased + reset",
         "detected": "P062F" in st["latched"], "latency_ms": None, "ftti_ms": None,
         "dtc": dtc_info(cx, "P062F"), "state_after_boot": st["state"], "boot": b}
    r["pass"] = r["detected"] and st["state"] == "DEGRADED"
    return r


CHECKS = {
    "SR-01a": lambda cx: chk_app_oor(cx, "SR-01a", 1, False),
    "SR-01b": lambda cx: chk_app_oor(cx, "SR-01b", 1, True),
    "SR-02a": lambda cx: chk_app_oor(cx, "SR-02a", 2, False),
    "SR-02b": lambda cx: chk_app_oor(cx, "SR-02b", 2, True),
    "SR-03": chk_corr,
    "SR-04": chk_both,
    "SR-05": chk_bto,
    "SR-06": chk_brake_cancels_cruise,
    "SR-07": chk_speed_lost,
    "SR-08a": lambda cx: chk_e2e(cx, "crc"),
    "SR-08b": lambda cx: chk_e2e(cx, "counter"),
    "SR-09": chk_plaus,
    "SR-10": chk_watchdog,
    "SR-11": chk_overrun,
}
DESTRUCTIVE = {"SR-12": chk_cal}


def run(ecu, only=None, include_destructive=False, sim=False, verbose=True):
    cal = ecu.info()
    if not cal or cal.get("cal") != "EE":
        raise SystemExit("ECU has no stored pedal calibration: run `make calibrate` and `make dtc-clear` first")
    bench = Bench(ecu)
    bench.start(0.0, driver=pedal(0))
    time.sleep(0.8)
    cx = Ctx(ecu, bench, cal)
    checks = dict(CHECKS)
    if include_destructive:
        checks.update(DESTRUCTIVE)
    out = []
    try:
        for sr, fn in checks.items():
            if only and sr not in only:
                continue
            try:
                r = fn(cx)
            except Exception as ex:   # keep going, record the failure
                r = {"id": sr, "pass": False, "error": "%s: %s" % (type(ex).__name__, ex)}
            out.append(r)
            if verbose:
                print("%-7s %-46s latency %7s ms  FTTI %5s ms  %s %s" % (
                    r["id"], r.get("check", "")[:46], r.get("latency_ms"), r.get("ftti_ms"),
                    "PASS" if r["pass"] else "FAIL", r.get("error", "")))
        baseline(cx)
    finally:
        bench.stop()
    return {"stage": 3, "kind": "safety_check", "timestamp": _dt.datetime.now().isoformat(timespec="seconds"),
            "target": "simulated ECU (host) - NOT valid for results" if sim else "ELEGOO UNO R3 (ATmega328P @16 MHz)",
            "method": "HIL injection, latency measured on the Mac (upper bound, includes transport)",
            "dtc_table": dict(DTCS),
            "passed": sum(1 for r in out if r["pass"]), "total": len(out), "checks": out}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=None)
    ap.add_argument("--boot-wait", type=float, default=3.0)
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--only", nargs="*")
    ap.add_argument("--include-destructive", action="store_true", help="also SR-12 (erases calibration)")
    ap.add_argument("--out", default="results/stage3_safety_check.json")
    a = ap.parse_args(argv)
    port = a.port or find_port()
    if not port:
        sys.exit("No serial port found. Plug in the UNO and run: arduino-cli board list")
    ecu = Ecu(port, a.boot_wait)
    try:
        res = run(ecu, a.only, a.include_destructive, a.sim)
    finally:
        ecu.close()
    print("\n%d / %d checks passed" % (res["passed"], res["total"]))
    save_json(a.out, res)
    return 0 if res["passed"] == res["total"] else 1


if __name__ == "__main__":
    sys.exit(main())
