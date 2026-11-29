"""SIL: the firmware's control code + vehicle model, faster than real time.
These are the acceptance limits for the cruise controller."""
import os

import pytest

from conftest import SIL_LIB
import sil
from scenarios import SCENARIOS

pytestmark = pytest.mark.skipif(not os.path.exists(SIL_LIB), reason="make build/host/libdbw_sil.so")


def run(name):
    return sil.run(SCENARIOS[name](), SIL_LIB)[1]


def test_flat_holds_speed_and_brake_cancels():
    m = run("flat")
    assert m["set_kmh"] == 100
    assert m["error_10_to_40s"]["max_abs_kmh"] < 0.3
    assert m["brake_cancel_ms"] is not None and m["brake_cancel_ms"] <= 50
    assert m["cruise_state_after_brake"] == "STANDBY"


def test_hill_5pct_bounded_dip_and_zero_steady_error():
    m = run("hill")
    assert m["error_climb_15_to_50s"]["min_kmh"] > -2.5
    assert m["error_crest_50_to_70s"]["max_kmh"] < 2.5
    assert m["error_steady_on_hill_35_to_50s"]["max_abs_kmh"] < 0.3


def test_set_speed_step():
    m = run("setchange")
    assert (m["set_from_kmh"], m["set_to_kmh"]) == (80, 100)
    assert m["overshoot_kmh"] < 1.0
    assert m["settling_1kmh_s"] < 15
    assert m["error_steady_45_to_55s"]["max_abs_kmh"] < 0.3


def test_pedal_override_and_cancel():
    ecu = sil.SilEcu(SIL_LIB)
    for _ in range(5):
        o = ecu.step(300, 100.0, 0, 0, 0)
    for k in range(5):
        o = ecu.step(300, 100.0, 0, 1, 0)       # SET
    for _ in range(5):
        o = ecu.step(900, 100.0, 0, 0, 0)       # driver floors it
    assert o["state"] == "OVERRIDE" and o["torque"] == o["driver"]
    for _ in range(5):
        o = ecu.step(0, 100.0, 0, 0, 1)         # CANCEL
    assert o["state"] == "STANDBY" and o["set_kmh"] == 100
    o = ecu.step(0, 100.0, 0, 0, 0, speed_valid=False)
    assert o["state"] == "OFF" and o["set_kmh"] == 0
