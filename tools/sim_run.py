#!/usr/bin/env python3
"""Starts the simulated ECU on a virtual port, runs monitor.py against it, stops it.

  python tools/sim_run.py --sim build/host/ecu_sim -- monitor measure --duration 5
  python tools/sim_run.py --sim build/host/ecu_sim -- bench cruise --scenario flat
"""
from __future__ import annotations

import argparse
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))


def start_sim(sim: str, port: str, extra=()):
    if os.path.lexists(port):
        os.unlink(port)
    if "--no-seed-cal" in extra:
        extra = [x for x in extra if x != "--no-seed-cal"]
    else:
        extra = list(extra) + ["--seed-cal"]
    proc = subprocess.Popen([sim, "--pty", port, *extra], stdin=subprocess.PIPE,
                            stderr=subprocess.DEVNULL)
    end = time.monotonic() + 5
    while not os.path.exists(port):
        if time.monotonic() > end or proc.poll() is not None:
            proc.kill()
            raise RuntimeError("simulator did not start")
        time.sleep(0.02)
    return proc


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim", required=True)
    ap.add_argument("--port", default="/tmp/dbw-ecu-sim")
    ap.add_argument("monitor_args", nargs=argparse.REMAINDER)
    a = ap.parse_args()
    margs = [x for x in a.monitor_args if x != "--"]
    proc = start_sim(a.sim, a.port)
    try:
        sys.path.insert(0, HERE)
        tool = margs.pop(0) if margs and margs[0] in ("monitor", "bench", "diag", "safety_check", "campaign") else "monitor"
        mod = __import__(tool)
        common = ["--port", a.port, "--boot-wait", "0.3"] + ([] if tool == "diag" else ["--sim"])
        return mod.main(common + margs)
    finally:
        proc.terminate()
        proc.wait(timeout=5)


if __name__ == "__main__":
    sys.exit(main())
