"""Driving scenarios shared by the SIL runner (sil.py) and the HIL bench (bench.py).

A scenario scripts the "virtual driver" (pedal, brake, SET, CANCEL) and the
road grade over time, and computes metrics from the logged run.
"""
from __future__ import annotations

import math
import os
import sys
from dataclasses import dataclass, field

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gen_pedal_map import PEDAL_PM, SPEED_DKMH, table  # noqa: E402
from vehicle import Vehicle, VehicleParams  # noqa: E402

CRUISE_STATES = ["OFF", "STANDBY", "ACTIVE", "OVERRIDE"]


# ---- Python mirror of the ECU pedal map (for initial conditions) -------------
_TABLE = table(VehicleParams())


def _interp(ax, v):
    if v <= ax[0]:
        return 0, 0.0
    if v >= ax[-1]:
        return len(ax) - 2, 1.0
    for i in range(len(ax) - 1):
        if v < ax[i + 1]:
            return i, (v - ax[i]) / (ax[i + 1] - ax[i])
    return len(ax) - 2, 1.0


def pedal_map(pedal_pm: float, speed_kmh: float) -> float:
    i, fx = _interp(PEDAL_PM, pedal_pm)
    j, fy = _interp(SPEED_DKMH, speed_kmh * 10)
    z0 = _TABLE[j][i] + (_TABLE[j][i + 1] - _TABLE[j][i]) * fx
    z1 = _TABLE[j + 1][i] + (_TABLE[j + 1][i + 1] - _TABLE[j + 1][i]) * fx
    return z0 + (z1 - z0) * fy


def pedal_for_torque(t_nm: float, speed_kmh: float) -> int:
    lo, hi = 0.0, 1000.0
    for _ in range(40):
        mid = (lo + hi) / 2
        if pedal_map(mid, speed_kmh) < t_nm:
            lo = mid
        else:
            hi = mid
    return int(round(hi))


@dataclass
class Inputs:
    pedal_pm: int = 0
    brake: bool = False
    set: bool = False
    cancel: bool = False
    grade_pct: float = 0.0
    raw1: int | None = None   # if set: inject raw ADC values for both tracks instead of pedal_pm
    raw2: int | None = None


def _pulse(t, starts, width=0.15):
    return any(s <= t < s + width for s in starts)


def _ramp(t, t0, t1, a, b):
    if t <= t0:
        return a
    if t >= t1:
        return b
    return a + (b - a) * (t - t0) / (t1 - t0)


@dataclass
class Scenario:
    name: str
    duration_s: float
    v0_kmh: float
    set_at_s: float = 2.0
    hold_pedal_pm: int = 0
    taps_at: list = field(default_factory=list)   # extra SET taps
    brake_at: float | None = None

    def __post_init__(self):
        self.hold_pedal_pm = pedal_for_torque(Vehicle().steady_torque(self.v0_kmh), self.v0_kmh)

    def grade(self, t: float) -> float:
        return 0.0

    def inputs(self, t: float) -> Inputs:
        pedal = self.hold_pedal_pm if t < self.set_at_s + 0.3 else 0
        brake = self.brake_at is not None and self.brake_at <= t < self.brake_at + 0.5
        return Inputs(pedal_pm=pedal, brake=brake,
                      set=_pulse(t, [self.set_at_s] + list(self.taps_at)),
                      cancel=False, grade_pct=self.grade(t))

    # ---- metrics ----
    @staticmethod
    def _window(log, t0, t1):
        return [r for r in log if t0 <= r["t"] < t1]

    @staticmethod
    def _err_stats(rows):
        errs = [r["v_kmh"] - r["set_kmh"] for r in rows if r["set_kmh"] > 0]
        if not errs:
            return {"n": 0}
        return {
            "n": len(errs),
            "mean_kmh": round(sum(errs) / len(errs), 3),
            "rms_kmh": round(math.sqrt(sum(e * e for e in errs) / len(errs)), 3),
            "max_abs_kmh": round(max(abs(e) for e in errs), 3),
            "min_kmh": round(min(errs), 3),
            "max_kmh": round(max(errs), 3),
        }

    def metrics(self, log) -> dict:
        raise NotImplementedError


class Flat(Scenario):
    def __init__(self):
        super().__init__("flat", 44.0, 100.0, brake_at=40.0)

    def metrics(self, log):
        m = {"set_kmh": _set_after(log, 3.0),
             "error_10_to_40s": self._err_stats(self._window(log, 10.0, 40.0))}
        m["brake_cancel_ms"] = _state_change_ms(log, 40.0, lambda s: s not in ("ACTIVE", "OVERRIDE"))
        m["cruise_state_after_brake"] = _state_at(log, 43.0)
        return m


class Hill(Scenario):
    def __init__(self):
        super().__init__("hill", 75.0, 100.0)

    def grade(self, t):
        if t < 50:
            return _ramp(t, 15.0, 20.0, 0.0, 5.0)
        return _ramp(t, 50.0, 55.0, 5.0, 0.0)

    def metrics(self, log):
        climb = self._window(log, 15.0, 50.0)
        crest = self._window(log, 50.0, 70.0)
        return {
            "set_kmh": _set_after(log, 3.0),
            "grade_max_pct": 5.0,
            "error_climb_15_to_50s": self._err_stats(climb),
            "error_crest_50_to_70s": self._err_stats(crest),
            "error_steady_on_hill_35_to_50s": self._err_stats(self._window(log, 35.0, 50.0)),
            "error_overall_10_to_75s": self._err_stats(self._window(log, 10.0, 75.0)),
        }


class SetChange(Scenario):
    def __init__(self):
        super().__init__("setchange", 55.0, 80.0, taps_at=[20.0, 20.4, 20.8, 21.2])

    def metrics(self, log):
        s0, s1 = _set_after(log, 3.0), _set_after(log, 22.0)
        step = s1 - s0
        after = self._window(log, 20.0, 55.0)
        v10, v90 = s0 + 0.1 * step, s0 + 0.9 * step
        t10 = next((r["t"] for r in after if r["v_kmh"] >= v10), None)
        t90 = next((r["t"] for r in after if r["v_kmh"] >= v90), None)
        vmax = max(r["v_kmh"] for r in after)
        settle = None
        for r in reversed(after):
            if abs(r["v_kmh"] - s1) > 1.0:
                settle = round(r["t"] - 20.0, 2)
                break
        return {
            "set_from_kmh": s0, "set_to_kmh": s1,
            "rise_10_90_s": round(t90 - t10, 2) if t10 and t90 else None,
            "overshoot_kmh": round(vmax - s1, 3),
            "settling_1kmh_s": settle,
            "error_steady_45_to_55s": self._err_stats(self._window(log, 45.0, 55.0)),
            "error_before_step_10_to_20s": self._err_stats(self._window(log, 10.0, 20.0)),
        }


def _set_after(log, t):
    r = next((r for r in log if r["t"] >= t), log[-1])
    return r["set_kmh"]


def _state_at(log, t):
    r = next((r for r in log if r["t"] >= t), log[-1])
    return r["cruise"]


def _state_change_ms(log, t0, pred):
    r = next((r for r in log if r["t"] >= t0 and pred(r["cruise"])), None)
    return None if r is None else round((r["t"] - t0) * 1000.0, 1)


SCENARIOS = {"flat": Flat, "hill": Hill, "setchange": SetChange}
