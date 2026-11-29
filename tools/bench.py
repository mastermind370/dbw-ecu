#!/usr/bin/env python3
"""HIL bench: real-time 100 Hz vehicle model on the Mac, closed loop with the ECU.

  python tools/bench.py bus --duration 60            # frame rates, E2E errors, RTT, ECU timing
  python tools/bench.py cruise --scenario all        # flat / hill / setchange -> JSON + PNG
  python tools/bench.py drive                        # you drive with the real pedal + buttons
Each 10 ms tick: read ECU frames -> step vehicle model -> send VEH_Speed (+ HIL_Driver).
The bench can also run in a background thread (start/apply/wait_until/stop) with
fault injection on the bus and the pedal; safety_check.py uses that.
"""
from __future__ import annotations

import argparse
import collections
import csv
import datetime as _dt
import json
import math
import os
import queue
import sys
import threading
import time
from dataclasses import dataclass

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from link import (HF_BRAKE, HF_CANCEL, HF_PEDAL_OVR, HF_RAW_OVR, HF_SET, ID_DIAG_REQ,  # noqa: E402
                  ID_ECU_STATUS, ID_ECU_TRQ, ID_HIL_DRIVER, ID_VEH_SPEED, TF_BRAKE, TF_PEDAL_FAULT,
                  E2ERx, E2ETx, pack_hil_driver, pack_veh_speed, unpack_ecu_status, unpack_ecu_trq)
from protocol import Ecu, StatsCollector  # noqa: E402
from scenarios import SCENARIOS, Inputs  # noqa: E402
from serial_port import find_port  # noqa: E402
from vehicle import Vehicle  # noqa: E402

DT = 0.01
ECU_TIMEOUT_S = 0.1


@dataclass
class Fault:
    """Bus / link faults applied by the bench (car side) to VEH_Speed and HIL_Driver."""
    drop_speed: bool = False        # stop sending VEH_Speed (bus silence for that message)
    corrupt_crc: bool = False       # flip CRC bits
    repeat_counter: bool = False    # resend the previous alive counter
    skip_counters: int = 0          # jump the counter by N (frames "lost")
    speed_offset_kmh: float = 0.0   # signal value error (implausible speed)
    delay_s: float = 0.0            # deliver VEH_Speed late
    stop_hil: bool = False          # stop the HIL_Driver message
    count: int = 0                  # > 0: apply to this many ticks, then clear automatically


def pct(vals, p):
    if not vals:
        return None
    s = sorted(vals)
    k = (len(s) - 1) * p / 100.0
    f = math.floor(k)
    c = min(f + 1, len(s) - 1)
    return s[f] + (s[c] - s[f]) * (k - f)


def ms_stats(vals_s):
    v = [x * 1000.0 for x in vals_s]
    if not v:
        return {"n": 0}
    return {"n": len(v), "mean_ms": round(sum(v) / len(v), 3), "p50_ms": round(pct(v, 50), 3),
            "p95_ms": round(pct(v, 95), 3), "p99_ms": round(pct(v, 99), 3),
            "max_ms": round(max(v), 3), "min_ms": round(min(v), 3)}


class Bench:
    def __init__(self, ecu: Ecu):
        self.ecu = ecu
        self.link = ecu.link
        self.watch = queue.Queue()      # (t_rx, kind, msg) for observers
        self.fault = Fault()
        self.driver = None
        self.mark_t = None
        self._pending = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thr = None
        self.t_reset = None
        self.latest_trq = None
        self.latest_st = None
        self.ramp_target = None
        self.state_counts = collections.Counter()   # ECU safety state per status frame

    # ---- background control (thread-safe) ----
    def apply(self, driver="keep", fault=None, set_speed_kmh=None, mark=True):
        """Changes take effect at the next tick; mark_t = send time of that tick."""
        with self._lock:
            self._pending = (driver, fault, set_speed_kmh, mark)
            self.mark_t = None

    def wait_mark(self, timeout=1.0):
        end = time.monotonic() + timeout
        while self.mark_t is None and time.monotonic() < end:
            time.sleep(0.001)
        return self.mark_t

    def wait_speed(self, timeout=5.0):
        end = time.monotonic() + timeout
        while self.ramp_target is not None and time.monotonic() < end:
            time.sleep(0.01)

    def wait_until(self, pred, timeout, after=None):
        """pred(kind, msg) on every ECU frame received at/after `after`;
        returns t_rx of the first match or None."""
        end = time.monotonic() + timeout
        while True:
            left = end - time.monotonic()
            if left <= 0:
                return None
            try:
                tr, kind, msg = self.watch.get(timeout=left)
            except queue.Empty:
                return None
            if (after is None or tr >= after) and pred(kind, msg):
                return tr

    def flush_watch(self):
        while True:
            try:
                self.watch.get_nowait()
            except queue.Empty:
                return

    def start(self, v0_kmh=0.0, driver=None):
        self.driver = driver
        self._stop.clear()
        self._thr = threading.Thread(target=self.run, kwargs=dict(
            duration_s=1e9, v0_kmh=v0_kmh, driver=driver, reset_at_s=None), daemon=True)
        self._thr.start()

    def stop(self):
        self._stop.set()
        if self._thr:
            self._thr.join(timeout=2.0)

    # ---- the loop ----
    def run(self, duration_s, v0_kmh=0.0, driver=None, reset_at_s=0.5, tail_s=0.0,
            print_every_s=None, preroll_s=0.3):
        """driver: callable(t) -> Inputs (HIL injection), or None (physical driver).
        During the pre-roll, frames flow (E2E sync, injection active) but the car
        is frozen, so the run starts from a consistent ECU state."""
        link, ecu = self.link, self.ecu
        self.driver = driver
        rx_trq, rx_st = E2ERx(ID_ECU_TRQ), E2ERx(ID_ECU_STATUS)
        tx_spd, tx_hil = E2ETx(ID_VEH_SPEED), E2ETx(ID_HIL_DRIVER)
        car = Vehicle(v0_kmh=v0_kmh)
        car.t_act = car.steady_torque(v0_kmh) if v0_kmh > 0 else 0.0
        car.t_applied = car.t_act
        self.car = car
        stats = StatsCollector()
        ecu.stats = stats
        trq, st = None, None
        last_trq_t = None
        send_t = {}
        last_echo = None
        rtt, dwell, late = [], [], []
        overruns = resyncs = ecu_timeouts = 0
        trq_times = []
        log = []
        delayed = collections.deque()
        reset_sent = reset_at_s is None
        n_total = int(round((duration_s + tail_s) / DT))
        n_main = int(round(duration_s / DT))
        dec_err0 = link.dec.errors
        next_print = 0.0
        n_pre = int(round(preroll_s / DT))
        t0 = time.perf_counter() + 0.05 + preroll_s
        k = -n_pre
        while k < n_total and not self._stop.is_set():
            target = t0 + k * DT
            now = time.perf_counter()
            if target - now > 0.002:
                time.sleep(target - now - 0.0015)
            while time.perf_counter() < target:
                pass
            start = time.perf_counter()
            lateness = start - target
            if 0 <= k < n_main and reset_sent:
                late.append(lateness)
                if lateness > DT:
                    overruns += 1
            if lateness > 5 * DT:
                resyncs += 1
                t0 = start - k * DT
            t = max(0, k) * DT

            # ---- pending changes from another thread ----
            marking = False
            with self._lock:
                if self._pending:
                    drv, flt, vset, marking = self._pending
                    if drv != "keep":
                        self.driver = drv
                    if flt is not None:
                        self.fault = flt
                    if vset is not None:
                        self.ramp_target = vset   # moved in plausible steps, see below
                    self._pending = None
            if self.ramp_target is not None:
                # test convenience: bring the car to a speed quickly but within the ECU's
                # plausibility limit (5 km/h per frame) -> 2 km/h per tick
                dv = max(-2.0, min(2.0, self.ramp_target - car.v_kmh))
                car.v = max(0.0, car.v + dv / 3.6)
                car.t_act = car.t_applied = car.steady_torque(car.v_kmh)
                if abs(self.ramp_target - car.v_kmh) < 1e-6:
                    self.ramp_target = None
            driver = self.driver
            fault = self.fault

            # ---- receive ----
            for (tr, fid, d) in link.drain():
                if fid == ID_ECU_TRQ:
                    if rx_trq.check(d):
                        trq = unpack_ecu_trq(d)
                        self.latest_trq = trq
                        self.watch.put((tr, "trq", trq))
                        last_trq_t = tr
                        if reset_sent and 0 <= k < n_main:
                            trq_times.append(tr)
                elif fid == ID_ECU_STATUS:
                    if rx_st.check(d):
                        st = unpack_ecu_status(d)
                        self.latest_st = st
                        self.state_counts[st["safety"]] += 1
                        self.watch.put((tr, "st", st))
                        e = st["ping_echo"]
                        if e != last_echo and e in send_t and reset_sent and 0 <= k < n_main:
                            r = tr - send_t[e]
                            if 0 < r < 0.5:
                                rtt.append(r)
                                dwell.append(st["ping_dwell_ms"] / 1000.0)
                        last_echo = e
                else:
                    stats.feed(fid, d, tr)
            if last_trq_t is not None and start - last_trq_t > ECU_TIMEOUT_S:
                if trq is not None:
                    ecu_timeouts += 1
                trq = None
            torque_cmd = trq["torque_nm"] if trq else 0.0

            # ---- vehicle model ----
            u = driver(t) if driver else Inputs()
            ecu_brake = bool(trq and trq["flags"] & TF_BRAKE)
            if k >= 0:
                car.step(DT, torque_cmd, u.brake or ecu_brake, u.grade_pct)

            # ---- transmit ----
            ping = k & 0xFF
            tsend = time.perf_counter()
            if fault.drop_speed:
                tx_spd.protect(pack_veh_speed(0, ping))   # frame lost on the bus: counter still used
            else:
                if fault.repeat_counter:
                    tx_spd.counter = (tx_spd.counter - 1) % 15
                if fault.skip_counters:
                    tx_spd.counter = (tx_spd.counter + fault.skip_counters) % 15
                spd = max(0.0, car.v_kmh + fault.speed_offset_kmh)
                d = bytearray(tx_spd.protect(pack_veh_speed(int(round(spd * 100)), ping, 1)))
                if fault.corrupt_crc:
                    d[0] ^= 0x55
                if fault.delay_s > 0:
                    delayed.append((tsend + fault.delay_s, bytes(d), ping))
                else:
                    send_t[ping] = link.send(ID_VEH_SPEED, bytes(d))
            while delayed and delayed[0][0] <= tsend:
                _, d, p = delayed.popleft()
                send_t[p] = link.send(ID_VEH_SPEED, d)
            if driver and not fault.stop_hil:
                bits = (HF_BRAKE if u.brake else 0) | (HF_SET if u.set else 0) | (HF_CANCEL if u.cancel else 0)
                if getattr(u, "raw1", None) is not None:
                    hil = pack_hil_driver(u.raw1, bits | HF_RAW_OVR, u.raw2)
                else:
                    hil = pack_hil_driver(u.pedal_pm, bits | HF_PEDAL_OVR)
                link.send(ID_HIL_DRIVER, tx_hil.protect(hil))
            if marking:
                self.mark_t = tsend
            if fault.count > 0:
                fault.count -= 1
                if fault.count == 0:
                    with self._lock:
                        if self.fault is fault:
                            self.fault = Fault()

            if k < 0:
                k += 1
                continue
            if not reset_sent and t >= reset_at_s:
                self.t_reset = link.send(ID_DIAG_REQ, b"r")
                reset_sent = True
                rx_trq.reset_counts()
                rx_st.reset_counts()
                dec_err0 = link.dec.errors

            log.append({"t": round(t, 3), "v_kmh": car.v_kmh,
                        "set_kmh": st["set_kmh"] if st else 0,
                        "torque_req": torque_cmd, "torque_act": car.t_applied,
                        "cruise": trq["cruise"] if trq else "NO_ECU",
                        "safety": st["safety"] if st else "NO_ECU",
                        "pedal_pm": u.pedal_pm, "grade_pct": u.grade_pct, "brake": u.brake or ecu_brake,
                        "ecu_flags": trq["flags"] if trq else -1, "late_ms": round(lateness * 1000, 3)})
            if print_every_s and t >= next_print:
                next_print = t + print_every_s
                flags = trq["flags"] if trq else 0
                print("t=%6.1fs  v=%6.1f km/h  set=%3s  torque=%6.0f Nm  cruise=%-8s %-9s %s%s" % (
                    t, car.v_kmh, st["set_kmh"] if st else "-", torque_cmd,
                    trq["cruise"] if trq else "NO ECU", st["safety"] if st else "",
                    "PEDAL-FAULT " if flags & TF_PEDAL_FAULT else "",
                    "BRAKE" if flags & TF_BRAKE else ""))
            k += 1

        span = (trq_times[-1] - trq_times[0]) if len(trq_times) > 1 else 0.0
        mac = {
            "loop_period_ms": DT * 1000,
            "loop_lateness": ms_stats(late),
            "loop_overruns": overruns, "loop_resyncs": resyncs,
            "ecu_frames_rx": {"ECU_TrqReq_0x100": rx_trq.counts(), "ECU_Status_0x101": rx_st.counts()},
            "ecu_trq_rate_hz": round((len(trq_times) - 1) / span, 2) if span > 0 else None,
            "framing_errors": link.dec.errors - dec_err0,
            "car_side_ecu_timeouts": ecu_timeouts,
            "rtt": ms_stats(rtt), "ecu_dwell": ms_stats(dwell),
            "rtt_minus_dwell": ms_stats([a - b for a, b in zip(rtt, dwell)]),
        }
        return log, mac, stats


# ---- output helpers ---------------------------------------------------------------
def now_iso():
    return _dt.datetime.now().isoformat(timespec="seconds")


def save_json(path, data):
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with open(path, "w") as f:
        json.dump(data, f, indent=2)
    print("saved %s" % path)


def save_csv(path, log):
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(log[0].keys()))
        w.writeheader()
        w.writerows(log)
    print("saved %s" % path)


def save_plot(path, log, title):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t = [r["t"] for r in log]
    fig, ax = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    ax[0].plot(t, [r["v_kmh"] for r in log], label="vehicle speed", color="#1f5fa8")
    ax[0].plot(t, [r["set_kmh"] or float("nan") for r in log], "--", label="set speed", color="#c0392b")
    ax[0].set_ylabel("km/h")
    ax[0].legend(loc="best")
    ax[0].grid(alpha=0.3)
    ax[1].plot(t, [r["torque_req"] for r in log], label="ECU torque request", color="#1f5fa8")
    ax[1].plot(t, [r["torque_act"] for r in log], label="applied (lag + limits)", color="#e67e22", alpha=0.8)
    ax[1].set_ylabel("Nm at wheels")
    ax[1].legend(loc="best")
    ax[1].grid(alpha=0.3)
    ax[2].plot(t, [r["grade_pct"] for r in log], label="road grade %", color="#27ae60")
    states = {"OFF": 0, "STANDBY": 1, "ACTIVE": 2, "OVERRIDE": 3, "NO_ECU": -1}
    ax[2].step(t, [states.get(r["cruise"], -1) for r in log], where="post", label="cruise state (0 OFF..3 OVR)",
               color="#8e44ad")
    ax[2].set_xlabel("time [s]")
    ax[2].legend(loc="best")
    ax[2].grid(alpha=0.3)
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)
    print("saved %s" % path)


def target_name(args):
    return "simulated ECU (host) - NOT valid for results" if args.sim else "ELEGOO UNO R3 (ATmega328P @16 MHz)"


# ---- commands -----------------------------------------------------------------------
def cmd_bus(ecu, args) -> int:
    print("bus test: car stationary, cruise off, %.0f s ..." % args.duration)
    idle = lambda t: Inputs()  # noqa: E731  HIL frames on, all inputs released
    bench = Bench(ecu)
    _, mac, stats = bench.run(args.duration, 0.0, driver=idle, reset_at_s=1.0, tail_s=1.5,
                              print_every_s=10.0)
    ecu_sum = stats.summary()
    rx = ecu_sum.get("ecu_rx_veh_speed", {})
    t44 = stats.mux_t.get(0x44)
    window = (t44 - bench.t_reset) if (t44 and bench.t_reset) else None
    res = {"stage": 3, "kind": "bus", "timestamp": now_iso(), "target": target_name(args),
           "port": ecu.port_name, "duration_s": args.duration, "baud": 115200,
           "mac": mac, "ecu": ecu_sum,
           "ecu_rx_veh_speed_rate_hz": round(rx.get("ok", 0) / window, 2) if (rx and window) else None}
    m = mac
    print("\n=== bus (%s) ===" % res["target"])
    print("ECU->Mac 0x100: %s | 0x101: %s | framing errors %s" % (
        m["ecu_frames_rx"]["ECU_TrqReq_0x100"], m["ecu_frames_rx"]["ECU_Status_0x101"], m["framing_errors"]))
    print("ECU->Mac TrqReq rate %s Hz" % m["ecu_trq_rate_hz"])
    print("Mac->ECU VEH_Speed seen by ECU: %s, rate %s Hz" % (rx, res["ecu_rx_veh_speed_rate_hz"]))
    print("ECU link: %s | HIL_Driver: %s" % (ecu_sum.get("ecu_rx_link"), ecu_sum.get("ecu_rx_hil_driver")))
    print("RTT: %s" % m["rtt"])
    print("ECU dwell: %s" % m["ecu_dwell"])
    print("Mac loop lateness: %s, overruns %s, resyncs %s" % (m["loop_lateness"], m["loop_overruns"],
                                                               m["loop_resyncs"]))
    s = ecu_sum.get("scheduler", {})
    if s:
        print("ECU busy avg/max %s/%s us, jitter avg/max %s/%s us, overruns %s, min free RAM %s B" % (
            s["busy_avg_us"], s["busy_max_us"], s["release_jitter_avg_us"], s["release_jitter_max_us"],
            s["overruns"], ecu_sum.get("ram_free_min_bytes")))
    print("ECU safety: %s" % ecu_sum.get("safety"))
    save_json(args.out, res)
    return 0


def cmd_cruise(ecu, args) -> int:
    names = list(SCENARIOS) if args.scenario == "all" else [args.scenario]
    rc = 0
    for n in names:
        scn = SCENARIOS[n]()
        print("\n--- scenario %s (%.0f s, starts at %.0f km/h) ---" % (n, scn.duration_s, scn.v0_kmh))
        log, mac, stats = Bench(ecu).run(scn.duration_s, scn.v0_kmh, driver=scn.inputs,
                                         reset_at_s=0.5, tail_s=0.0, print_every_s=5.0)
        metrics = scn.metrics(log)
        base = os.path.join(args.outdir, "stage%d_cruise_%s" % (args.stage, n))
        res = {"stage": args.stage, "kind": "cruise", "scenario": n, "timestamp": now_iso(),
               "target": target_name(args), "metrics": metrics,
               "safety_states_seen": sorted(set(r["safety"] for r in log)),
               "bus_during_run": {"rtt": mac["rtt"], "ecu_frames_rx": mac["ecu_frames_rx"],
                                  "loop_overruns": mac["loop_overruns"],
                                  "car_side_ecu_timeouts": mac["car_side_ecu_timeouts"]},
               "files": {"csv": base + ".csv", "png": base + ".png"}}
        print("metrics: %s" % json.dumps(metrics))
        save_json(base + ".json", res)
        save_csv(base + ".csv", log)
        save_plot(base + ".png", log, "Cruise HIL - %s (%s)" % (n, res["target"]))
        if mac["car_side_ecu_timeouts"]:
            print("WARNING: ECU frames timed out %d times during this run" % mac["car_side_ecu_timeouts"])
            rc = 1
        if res["safety_states_seen"] != ["NORMAL"]:
            print("WARNING: ECU was not in NORMAL for the whole run: %s (run `make dtc` and `make dtc-clear`)"
                  % res["safety_states_seen"])
            rc = 1
    return rc


def cmd_drive(ecu, args) -> int:
    print("Drive with the breadboard: pot = accelerator, D2 = brake, D3 = SET/RESUME, D4 = CANCEL.")
    print("Cruise engages above 30 km/h. Ctrl+C to stop.")
    try:
        Bench(ecu).run(args.duration, 0.0, driver=None, reset_at_s=0.5, print_every_s=0.5)
    except KeyboardInterrupt:
        print()
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=None)
    ap.add_argument("--boot-wait", type=float, default=3.0)
    ap.add_argument("--sim", action="store_true", help="mark results as simulator output")
    sub = ap.add_subparsers(dest="cmd", required=True)
    b = sub.add_parser("bus")
    b.add_argument("--duration", type=float, default=60.0)
    b.add_argument("--out", default="results/stage3_bus.json")
    c = sub.add_parser("cruise")
    c.add_argument("--scenario", default="all", choices=["all"] + list(SCENARIOS))
    c.add_argument("--outdir", default="results")
    c.add_argument("--stage", type=int, default=2)
    d = sub.add_parser("drive")
    d.add_argument("--duration", type=float, default=3600.0)
    args = ap.parse_args(argv)

    port = args.port or find_port()
    if not port:
        sys.exit("No serial port found. Plug in the UNO and run: arduino-cli board list")
    print("port: %s" % port)
    ecu = Ecu(port, args.boot_wait)
    try:
        return {"bus": cmd_bus, "cruise": cmd_cruise, "drive": cmd_drive}[args.cmd](ecu, args)
    finally:
        ecu.close()


if __name__ == "__main__":
    sys.exit(main())
