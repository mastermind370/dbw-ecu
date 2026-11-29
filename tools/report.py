#!/usr/bin/env python3
"""Builds the results section of README.md and resume bullets from results/*.json.
Only numbers that were actually measured are used; anything missing is listed
as "not measured yet" with the command that produces it. Simulator results
(target contains "simulated") are ignored.
  python tools/report.py            -> README.md (between RESULTS markers), results/resume_bullets.md
"""
from __future__ import annotations

import glob
import json
import os
import sys

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
R = os.path.join(ROOT, "results")


def load(name):
    p = os.path.join(R, name)
    if not os.path.exists(p):
        return None
    d = json.load(open(p))
    return None if "simulated" in str(d.get("target", "")) else d


def latest(pattern):
    files = sorted(glob.glob(os.path.join(R, pattern)), reverse=True)
    for f in files:
        d = load(os.path.basename(f))
        if d:
            return d
    return None


def g(d, *path):
    for p in path:
        if d is None:
            return None
        d = d.get(p) if isinstance(d, dict) else None
    return d


def es(d, key, field):
    """error-stat field from cruise metrics, or None if the run had no cruise data."""
    return g(d, "metrics", key, field)


def main() -> int:
    build = latest("stage*_build.json")
    timing = latest("stage*_timing_idle.json") or load("stage1_timing.json")
    bus = latest("stage*_bus.json")
    cr = {n: latest("stage*_cruise_%s.json" % n) for n in ("flat", "hill", "setchange")}
    safety = load("stage3_safety_check.json")
    camp = load("stage4_campaign.json")
    phys = load("stage4_physical.json")
    missing, rows = [], []

    def row(label, val, cmd):
        if val is None:
            missing.append("%s (`%s`)" % (label, cmd))
            rows.append("| %s | not measured yet (`%s`) |" % (label, cmd))
        else:
            rows.append("| %s | %s |" % (label, val))

    row("Flash / static RAM", build and "%d B (%.1f %%) / %d B (%.1f %%)" % (
        build["flash_used_bytes"], build["flash_used_pct"], build["ram_static_bytes"], build["ram_static_pct"]),
        "make build")
    s = g(timing, "scheduler")
    row("Scheduler busy avg / max per 10 ms tick", s and "%s / %s µs (%s %% / %s %% CPU)" % (
        s["busy_avg_us"], s["busy_max_us"], s["cpu_load_avg_pct"], s["cpu_load_max_pct"]), "make measure")
    row("Release jitter avg / max", s and "%s / %s µs, overruns %s" % (
        s["release_jitter_avg_us"], s["release_jitter_max_us"], s["overruns"]), "make measure")
    row("Min free RAM (stack high-water)", g(timing, "ram_free_min_bytes") and "%s B" % timing["ram_free_min_bytes"],
        "make measure")
    m = g(bus, "mac")
    if m:
        e1 = m["ecu_frames_rx"]["ECU_TrqReq_0x100"]
        rx = g(bus, "ecu", "ecu_rx_veh_speed") or {}
        row("Bus frame rate ECU→car / car→ECU", "%s Hz / %s Hz" % (m["ecu_trq_rate_hz"], bus.get("ecu_rx_veh_speed_rate_hz")),
            "make bus")
        row("E2E errors (CRC / sequence) over the bus test", "%d / %d of %d frames (ECU→car), %s / %s of %s (car→ECU)" % (
            e1["crc_err"], e1["seq_err"], e1["ok"], rx.get("crc_err"), rx.get("seq_err"), rx.get("ok")), "make bus")
        row("Round-trip latency p50 / p99 / max", "%s / %s / %s ms (ECU dwell mean %s ms)" % (
            m["rtt"].get("p50_ms"), m["rtt"].get("p99_ms"), m["rtt"].get("max_ms"), m["ecu_dwell"].get("mean_ms")),
            "make bus")
    else:
        row("Bus results", None, "make bus")
    f_rms, f_max = es(cr["flat"], "error_10_to_40s", "rms_kmh"), es(cr["flat"], "error_10_to_40s", "max_abs_kmh")
    row("Cruise flat: RMS / max error", f_rms is not None and "%s / %s km/h" % (f_rms, f_max), "make cruise")
    h_dip, h_ovs = es(cr["hill"], "error_climb_15_to_50s", "min_kmh"), es(cr["hill"], "error_crest_50_to_70s", "max_kmh")
    row("Cruise 5 % hill: max dip / max overshoot", h_dip is not None and "%s / +%s km/h" % (h_dip, h_ovs),
        "make cruise (ECU must be NORMAL)")
    sc = g(cr["setchange"], "metrics")
    if sc and sc.get("rise_10_90_s") is None:
        sc = None
    row("Cruise 80→100 km/h: rise / overshoot / settling", sc and "%s s / %s km/h / %s s" % (
        sc["rise_10_90_s"], sc["overshoot_kmh"], sc["settling_1kmh_s"]), "make cruise (ECU must be NORMAL)")
    if safety:
        lats = {c["id"]: c.get("latency_ms") for c in safety["checks"]}
        row("Safety requirement checks", "%d / %d pass; latencies: %s" % (
            safety["passed"], safety["total"], ", ".join("%s %s ms" % (k, v) for k, v in lats.items())), "make safety")
    else:
        row("Safety requirement checks", None, "make safety")
    row("Fault-injection campaign", camp and "%d injections; singles tolerated: %s; bursts within FTTI %d/%d; worst detection %s ms" % (
        camp["total_injections"], camp["singles"]["pass"], camp["bursts_within_ftti"], camp["burst_injections"],
        camp["worst_latency_ms"]), "make campaign")
    row("Physical faults (A0 open, A1 open, A1→5 V, brake+pedal)", phys and "%d / %d pass; detection %s ms" % (
        phys["passed"], phys["total"], ", ".join("%s" % st.get("detection_ms") for st in phys["steps"])),
        "make physical")

    table = "| Metric (ELEGOO UNO R3) | Measured |\n|---|---|\n" + "\n".join(rows)
    readme = os.path.join(ROOT, "README.md")
    txt = open(readme).read()
    a, b = "<!-- RESULTS:BEGIN -->", "<!-- RESULTS:END -->"
    txt = txt[:txt.index(a) + len(a)] + "\n" + table + "\n" + txt[txt.index(b):]
    open(readme, "w").write(txt)

    bullets = []
    if build and s and m:
        bullets.append("Built a drive-by-wire throttle and cruise-control ECU in C/C++ on an 8-bit ATmega328P "
                       "(%.0f %% flash, %.0f %% RAM) with a 10 ms cooperative scheduler; worst-case tick %s µs "
                       "(%s %% CPU), max release jitter %s µs." % (build["flash_used_pct"], build["ram_static_pct"],
                                                                   s["busy_max_us"], s["cpu_load_max_pct"],
                                                                   s["release_jitter_max_us"]))
    if m:
        bullets.append("Designed a CAN-style bus over UART with AUTOSAR E2E-style protection (CRC-8 SAE J1850 + "
                       "alive counter) at 100 Hz each way; %d ECU frames with %d CRC errors, %s ms p99 round trip "
                       "to a real-time Python vehicle model (hardware-in-the-loop)." % (
                           e1["ok"], e1["crc_err"], m["rtt"].get("p99_ms")))
    if f_rms is not None and h_dip is not None and sc:
        bullets.append("Implemented a fixed-point PI cruise controller with anti-windup and feed-forward; HIL "
                       "results: %s km/h RMS error on flat road, %s km/h max dip on a 5 %% grade, %s km/h "
                       "overshoot on an 80→100 km/h set-speed step." % (f_rms, h_dip, sc["overshoot_kmh"]))
    if safety and camp:
        bullets.append("Wrote a 14-requirement safety concept (FTTI, detection, safe state) with dual-track "
                       "pedal plausibility, brake override, bus timeout/E2E monitoring, hardware watchdog and a "
                       "limp-home/safe-stop state machine; verified by %d automated fault injections, %d/%d "
                       "detected within FTTI (worst %s ms)." % (camp["total_injections"], camp["bursts_within_ftti"],
                                                                 camp["burst_injections"], camp["worst_latency_ms"]))
    if phys and phys.get("steps") and all("detection_ms" in st for st in phys["steps"]):
        bullets.append("Implemented OBD-style DTCs with ISO 14229 status bits, freeze frames and EEPROM "
                       "storage, readable via UDS (0x19/0x14/0x22) over ISO-TP; %d/%d physical wiring faults "
                       "detected (%s ms)." % (phys["passed"], phys["total"],
                                              ", ".join("%s" % st["detection_ms"] for st in phys["steps"])))
    out = "# Resume bullets (generated from measured results)\n\n" + "\n".join("- " + x for x in bullets)
    if missing:
        out += "\n\nNot measured yet (run these, then `make report` again):\n" + "\n".join("- " + x for x in missing)
    open(os.path.join(R, "resume_bullets.md"), "w").write(out + "\n")
    print(out)
    print("\nupdated README.md results section; wrote results/resume_bullets.md")
    return 0


if __name__ == "__main__":
    sys.exit(main())
