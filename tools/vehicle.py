"""Longitudinal vehicle model (the "car" in the HIL loop).

m dv/dt = F_wheel - F_aero - F_roll - F_grade - F_brake
  F_wheel = T_act / r,  T_act = first-order lag of the ECU torque request,
            limited by the powertrain: T_min <= T_act <= min(T_peak, P_max * r / v)
  F_aero  = 0.5 rho CdA v^2,  F_roll = Crr m g cos(theta),  F_grade = m g sin(theta)
Integrated with semi-implicit Euler at the loop step (10 ms). v >= 0.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

G = 9.81


@dataclass
class VehicleParams:
    mass_kg: float = 1500.0
    wheel_radius_m: float = 0.31
    cda_m2: float = 0.66          # Cd 0.30 x frontal area 2.2 m^2
    rho_kg_m3: float = 1.2
    crr: float = 0.010
    p_max_w: float = 100e3        # max power at the wheels
    t_peak_nm: float = 2400.0     # max wheel torque (low speed)
    t_min_nm: float = -300.0      # max engine-braking torque
    tau_act_s: float = 0.15       # torque actuator time constant
    brake_decel_mps2: float = 4.0 # service brake when the brake bit is set


def t_max_at(p: VehicleParams, v_mps: float) -> float:
    if v_mps < 0.1:
        return p.t_peak_nm
    return min(p.t_peak_nm, p.p_max_w * p.wheel_radius_m / v_mps)


class Vehicle:
    def __init__(self, params: VehicleParams | None = None, v0_kmh: float = 0.0):
        self.p = params or VehicleParams()
        self.v = v0_kmh / 3.6
        self.x = 0.0
        self.t_act = 0.0
        self.a = 0.0

    @property
    def v_kmh(self) -> float:
        return self.v * 3.6

    def steady_torque(self, v_kmh: float, grade_pct: float = 0.0) -> float:
        """Wheel torque that holds a constant speed (for initialisation)."""
        p, v = self.p, v_kmh / 3.6
        th = math.atan(grade_pct / 100.0)
        f = 0.5 * p.rho_kg_m3 * p.cda_m2 * v * v + p.crr * p.mass_kg * G * math.cos(th) \
            + p.mass_kg * G * math.sin(th)
        return f * p.wheel_radius_m

    def step(self, dt: float, t_req_nm: float, brake: bool, grade_pct: float) -> None:
        p = self.p
        self.t_act += (t_req_nm - self.t_act) * min(1.0, dt / p.tau_act_s)
        t = max(p.t_min_nm if self.v > 0.5 else 0.0, min(self.t_act, t_max_at(p, self.v)))
        th = math.atan(grade_pct / 100.0)
        f = t / p.wheel_radius_m
        f -= 0.5 * p.rho_kg_m3 * p.cda_m2 * self.v * self.v
        if self.v > 0.01:
            f -= p.crr * p.mass_kg * G * math.cos(th)
        f -= p.mass_kg * G * math.sin(th)
        if brake and self.v > 0.0:
            f -= p.brake_decel_mps2 * p.mass_kg
        self.a = f / p.mass_kg
        self.v = max(0.0, self.v + self.a * dt)
        self.x += self.v * dt
        self.t_applied = t
