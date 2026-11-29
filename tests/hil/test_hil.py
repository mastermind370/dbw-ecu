"""HIL test suite: every safety requirement + cruise behaviour, closed loop with
the vehicle model. Test IDs match docs/safety_requirements.md (traceability)."""
import time

import pytest

import safety_check
from safety_check import baseline, pedal
from scenarios import pedal_for_torque
from vehicle import Vehicle


@pytest.mark.parametrize("sr", list(safety_check.CHECKS))
def test_safety_requirement(cx, sr):
    r = safety_check.CHECKS[sr](cx)
    assert r["pass"], r


def test_cruise_holds_speed(cx):
    baseline(cx, v_kmh=100.0)
    pm = pedal_for_torque(Vehicle().steady_torque(100.0), 100.0)
    cx.bench.apply(driver=pedal(pm, set_until=0.2), mark=False)
    assert cx.bench.wait_until(lambda k, m: k == "trq" and m["cruise"] == "ACTIVE", 3.0)
    time.sleep(5.0)
    st = cx.bench.latest_st
    err = abs(cx.bench.car.v_kmh - st["set_kmh"])
    assert st["safety"] == "NORMAL" and err < 0.5, (cx.bench.car.v_kmh, st)
    cx.bench.apply(driver=pedal(0), mark=False)


def test_cancel_and_resume(cx):
    baseline(cx, v_kmh=80.0)
    cx.bench.apply(driver=pedal(150, set_until=0.2), mark=False)
    assert cx.bench.wait_until(lambda k, m: k == "trq" and m["cruise"] in ("ACTIVE", "OVERRIDE"), 3.0)
    from scenarios import Inputs
    cx.bench.apply(driver=lambda t, s={}: Inputs(cancel=s.setdefault("n", 0) < 15 and s.update(n=s["n"] + 1) is None),
                   mark=False)
    assert cx.bench.wait_until(lambda k, m: k == "trq" and m["cruise"] == "STANDBY", 2.0)
    cx.bench.apply(driver=pedal(0, set_until=0.2), mark=False)
    assert cx.bench.wait_until(lambda k, m: k == "trq" and m["cruise"] == "ACTIVE", 2.0)


def test_uds_read_and_clear(cx):
    baseline(cx)
    assert cx.ecu.sw_version().startswith("0.")
    assert cx.ecu.dtc_count(0x01) == 0
