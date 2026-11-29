#!/usr/bin/env python3
"""Stage 4 automated fault-injection campaign (HIL).

Part A - single faults that must be TOLERATED (frame discarded / sample
substituted, no state change), verified against the ECU's own error counters.
Part B - fault bursts that must be DETECTED within the FTTI, each repeated N
times, with detection latency measured on the Mac (upper bound, incl. transport).

  python tools/campaign.py                       # ~2000 singles + 105 bursts (~10 min)
  python tools/campaign.py --singles 200 --bursts 14
"""
from __future__ import annotations

import argparse
import datetime as _dt
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bench import Bench, Fault, pct, save_json  # noqa: E402
from protocol import Ecu  # noqa: E402
from safety_check import Ctx, baseline, dtc_info, measure, raws, state_is  # noqa: E402
from scenarios import Inputs, pedal_for_torque  # noqa: E402
from serial_port import find_port  # noqa: E402
from vehicle import Vehicle  # noqa: E402

V = 60.0
# name, share of singles, spacing [s], fault factory or "pedal", ECU counter that must count it
SINGLES = [
    ("drop_1_frame", 0.30, 0.05, lambda: Fault(drop_speed=True, count=1), "lost"),
    ("counter_skip_1", 0.30, 0.05, lambda: Fault(skip_counters=1, count=1), "lost"),
    ("crc_corrupt_1", 0.15, 0.25, lambda: Fault(corrupt_crc=True, count=1), "crc_err"),
    ("counter_repeat_1", 0.15, 0.25, lambda: Fault(repeat_counter=True, count=1), "repeated"),
    ("speed_glitch_1", 0.05, 0.40, lambda: Fault(speed_offset_kmh=40.0, count=1), None),
    ("pedal_glitch_2_samples", 0.05, 0.10, "pedal", None),
]


def glitch_driver(base_r1, r2, n=2):
    calls = {"n": 0}

    def f(t):
        calls["n"] += 1
        bad = calls["n"] <= n
        return Inputs(raw1=0 if bad else base_r1, raw2=r2)
    return f


def lat_stats(v):
    v = [x for x in v if x is not None]
    if not v:
        return {"n": 0}
    return {"n": len(v), "min_ms": round(min(v), 1), "mean_ms": round(sum(v) / len(v), 1),
            "p95_ms": round(pct(v, 95), 1), "max_ms": round(max(v), 1)}


def bursts_def(cx):
    r1, r2 = cx.raw_at(200)
    _, r2b = cx.raw_at(450)
    return [  # name, expected DTC, FTTI ms, fault, driver
        ("crc_burst", "U0415", 150, Fault(corrupt_crc=True), None),
        ("counter_repeat_burst", "U0415", 150, Fault(repeat_counter=True), None),
        ("bus_silence", "U0121", 200, Fault(drop_speed=True), None),
        ("delay_150ms", "U0121", 200, Fault(delay_s=0.15), None),
        ("speed_implausible", "P0501", 100, Fault(speed_offset_kmh=40.0), None),
        ("pedal_track1_open", "P2122", 100, None, (raws(r1, r2), raws(0, r2))),
        ("pedal_correlation", "P2138", 200, None, (raws(r1, r2), raws(r1, r2b))),
    ]


def run(ecu, n_singles, n_bursts, sim=False, log=print):
    cal = ecu.info()
    if not cal or cal.get("cal") != "EE":
        raise SystemExit("no stored calibration: run `make calibrate` first")
    bench = Bench(ecu)
    bench.start(0.0)
    time.sleep(0.8)
    cx = Ctx(ecu, bench, cal)
    pm = pedal_for_torque(Vehicle().steady_torque(V), V)
    r1, r2 = cx.raw_at(pm)
    out = {"singles": {}, "bursts": {}}
    try:
        # ---------- A: tolerated single faults ----------
        baseline(cx, v_kmh=V, driver=raws(r1, r2))
        time.sleep(1.0)
        c0 = dict(ecu.stats.summary().get("ecu_rx_veh_speed", {}))
        bench.state_counts.clear()
        injected = {}
        for name, share, gap, factory, _ in SINGLES:
            n = max(1, int(round(n_singles * share)))
            for _ in range(n):
                if factory == "pedal":
                    bench.apply(driver=glitch_driver(r1, r2), mark=False)
                else:
                    bench.apply(fault=factory(), mark=False)
                time.sleep(gap)
            if factory == "pedal":
                bench.apply(driver=raws(r1, r2), mark=False)
            injected[name] = n
            log("  singles %-24s %5d injected" % (name, n))
        time.sleep(1.5)                       # let the stats rotation catch up
        c1 = ecu.stats.summary().get("ecu_rx_veh_speed", {})
        delta = {k: c1.get(k, 0) - c0.get(k, 0) for k in ("crc_err", "repeated", "lost", "seq_err")}
        non_normal = sum(v for k, v in bench.state_counts.items() if k != "NORMAL")
        # a discarded (corrupted) frame also shows up as a counter gap ("lost") at the receiver;
        # two gaps back-to-back are classified WRONG_SEQ (2 frames) instead of lost
        exp = {"crc_err": injected["crc_corrupt_1"], "repeated": injected["counter_repeat_1"],
               "lost": injected["drop_1_frame"] + injected["counter_skip_1"] + injected["crc_corrupt_1"]}
        counters_ok = (delta["crc_err"] == exp["crc_err"] and delta["repeated"] == exp["repeated"] and
                       delta["lost"] + 2 * delta["seq_err"] == exp["lost"])
        out["singles"] = {
            "injected": injected, "total": sum(injected.values()),
            "ecu_counter_delta": delta, "expected_counter_delta": exp,
            "counters_match": counters_ok,
            "status_frames_not_normal": non_normal,
            "pass": non_normal == 0 and counters_ok,
        }
        log("  singles: counters %s expected %s, non-NORMAL frames %d" % (delta, exp, non_normal))

        # ---------- B: detected bursts ----------
        per = max(1, n_bursts // 7)
        for name, dtc, ftti, fault, drv in bursts_def(cx):
            lats, missed, dtc_ok = [], 0, 0
            for _ in range(per):
                baseline(cx, v_kmh=V, driver=(drv[0] if drv else raws(r1, r2)))
                t0, t1 = measure(cx, state_is("DEGRADED"), 1.5,
                                 driver=(drv[1] if drv else "keep"), fault=fault)
                if t1 is None:
                    missed += 1
                    lats.append(None)
                else:
                    lats.append((t1 - t0) * 1000.0)
                time.sleep(0.15)
                if dtc in ecu.safety_state()["failed"] or dtc in ecu.safety_state()["latched"]:
                    dtc_ok += 1
                bench.apply(fault=Fault(), mark=False)
            st = lat_stats(lats)
            within = sum(1 for x in lats if x is not None and x <= ftti)
            out["bursts"][name] = {"n": per, "expected_dtc": dtc, "ftti_ms": ftti, "detected": per - missed,
                                   "dtc_confirmed": dtc_ok, "within_ftti": within, "latency": st,
                                   "pass": within == per and dtc_ok == per}
            log("  burst %-22s %2d/%2d within FTTI %d ms, latency %s" % (name, within, per, ftti, st))
        out["last_dtc_detail"] = dtc_info(cx, "P2138")
        baseline(cx)
    finally:
        bench.stop()
    nb = sum(b["n"] for b in out["bursts"].values())
    out.update({
        "stage": 4, "kind": "fault_campaign",
        "timestamp": _dt.datetime.now().isoformat(timespec="seconds"),
        "target": "simulated ECU (host) - NOT valid for results" if sim else "ELEGOO UNO R3 (ATmega328P @16 MHz)",
        "total_injections": out["singles"]["total"] + nb, "burst_injections": nb,
        "bursts_within_ftti": sum(b["within_ftti"] for b in out["bursts"].values()),
        "worst_latency_ms": max((b["latency"].get("max_ms", 0) for b in out["bursts"].values()), default=None),
        "pass": out["singles"]["pass"] and all(b["pass"] for b in out["bursts"].values()),
    })
    return out


def plot(res, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    names = list(res["bursts"])
    fig, ax = plt.subplots(figsize=(9, 4))
    for i, n in enumerate(names):
        b = res["bursts"][n]
        ax.bar(i, b["latency"].get("mean_ms", 0), color="#1f5fa8", label="mean" if i == 0 else None)
        ax.plot([i, i], [b["latency"].get("min_ms", 0), b["latency"].get("max_ms", 0)], color="black")
        ax.plot([i - 0.4, i + 0.4], [b["ftti_ms"]] * 2, color="#c0392b", lw=2, label="FTTI" if i == 0 else None)
    ax.set_xticks(range(len(names)))
    ax.set_xticklabels(names, rotation=25, ha="right")
    ax.set_ylabel("detection latency [ms] (min-max bars)")
    ax.set_title("Fault detection latency vs FTTI (%d injections) - %s" % (res["total_injections"], res["target"]))
    ax.legend()
    ax.grid(alpha=0.3, axis="y")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    print("saved %s" % path)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port")
    ap.add_argument("--boot-wait", type=float, default=3.0)
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--singles", type=int, default=2000)
    ap.add_argument("--bursts", type=int, default=105)
    ap.add_argument("--out", default="results/stage4_campaign.json")
    a = ap.parse_args(argv)
    port = a.port or find_port()
    if not port:
        sys.exit("No serial port found")
    ecu = Ecu(port, a.boot_wait)
    try:
        res = run(ecu, a.singles, a.bursts, a.sim)
    finally:
        ecu.close()
    save_json(a.out, res)
    plot(res, os.path.splitext(a.out)[0] + ".png")
    print("\n%d injections, singles pass=%s, bursts within FTTI %d/%d, worst %s ms -> %s" % (
        res["total_injections"], res["singles"]["pass"], res["bursts_within_ftti"], res["burst_injections"],
        res["worst_latency_ms"], "PASS" if res["pass"] else "FAIL"))
    return 0 if res["pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
