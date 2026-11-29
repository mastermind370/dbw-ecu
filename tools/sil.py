#!/usr/bin/env python3
"""Software-in-the-loop: the firmware's control code (compiled for the host as
a shared library) drives the vehicle model, faster than real time.

  python tools/sil.py --lib build/host/libdbw_sil.so --scenario all
"""
from __future__ import annotations

import argparse
import ctypes
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from scenarios import CRUISE_STATES, SCENARIOS  # noqa: E402
from vehicle import Vehicle  # noqa: E402

DT = 0.01
DEFAULT_LIB = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "build", "host", "libdbw_sil.so")


class SilEcu:
    def __init__(self, lib_path: str = DEFAULT_LIB):
        self.lib = ctypes.CDLL(os.path.abspath(lib_path))
        self.lib.sil_step.argtypes = [ctypes.c_int] * 7 + [ctypes.POINTER(ctypes.c_int)]
        self.out = (ctypes.c_int * 7)()
        self.lib.sil_reset()

    def step(self, pedal_pm, speed_kmh, brake, set_, cancel, pedal_valid=True, speed_valid=True):
        self.lib.sil_step(int(pedal_pm), int(pedal_valid), int(round(speed_kmh * 100)),
                          int(speed_valid), int(brake), int(set_), int(cancel), self.out)
        o = self.out
        return {"torque": o[0], "driver": o[1], "cruise_nm": o[2], "state": CRUISE_STATES[o[3]],
                "set_kmh": o[4], "ref_kmh": o[5], "throttle_pm": o[6]}

    def pedal_map(self, pedal_pm, speed_c):
        return self.lib.sil_pedal_map(int(pedal_pm), int(speed_c))


def run(scn, lib_path=DEFAULT_LIB):
    ecu = SilEcu(lib_path)
    car = Vehicle(v0_kmh=scn.v0_kmh)
    car.t_act = car.steady_torque(scn.v0_kmh)
    log = []
    torque = car.t_act
    for k in range(int(scn.duration_s / DT)):
        t = k * DT
        u = scn.inputs(t)
        # ECU sees the speed measured this tick; its request acts on the next step.
        o = ecu.step(u.pedal_pm, car.v_kmh, u.brake, u.set, u.cancel)
        car.step(DT, torque, u.brake, u.grade_pct)
        torque = o["torque"]
        log.append({"t": round(t, 3), "v_kmh": car.v_kmh, "set_kmh": o["set_kmh"],
                    "torque_req": o["torque"], "torque_act": car.t_applied,
                    "cruise": o["state"], "pedal_pm": u.pedal_pm, "grade_pct": u.grade_pct,
                    "brake": u.brake})
    return log, scn.metrics(log)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--lib", default=DEFAULT_LIB)
    ap.add_argument("--scenario", default="all", choices=["all"] + list(SCENARIOS))
    ap.add_argument("--out", default=None, help="write metrics JSON here")
    a = ap.parse_args(argv)
    names = list(SCENARIOS) if a.scenario == "all" else [a.scenario]
    res = {}
    for n in names:
        _, m = run(SCENARIOS[n](), a.lib)
        res[n] = m
        print("%-10s %s" % (n, json.dumps(m)))
    if a.out:
        with open(a.out, "w") as f:
            json.dump({"kind": "sil_cruise", "note": "SIL: host-compiled controller, not hardware", **res}, f, indent=2)
    return 0


if __name__ == "__main__":
    sys.exit(main())
