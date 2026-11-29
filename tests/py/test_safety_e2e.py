"""Stage 3 end-to-end on the simulated ECU: fault injection, DTCs, UDS, resets."""
import os
import time

import pytest

from conftest import SIM
import safety_check
from bench import Bench, Fault
from protocol import Ecu, UdsError
from sim_run import start_sim

pytestmark = pytest.mark.skipif(not os.path.exists(SIM), reason="make build/host/ecu_sim")


@pytest.fixture
def ecu(tmp_path):
    port = str(tmp_path / "ecu")
    proc = start_sim(SIM, port, [])
    e = Ecu(port, 0.5)
    yield e
    e.close()
    proc.terminate()
    proc.wait()


def test_all_safety_checks_pass(ecu):
    res = safety_check.run(ecu, include_destructive=True, sim=True, verbose=False)
    failed = [c for c in res["checks"] if not c["pass"]]
    assert not failed, failed
    lat = {c["id"]: c["latency_ms"] for c in res["checks"]}
    assert lat["SR-01a"] < 60 and lat["SR-03"] < 160 and lat["SR-07"] < 160


def test_uds_services(ecu):
    assert ecu.sw_version() == "0.3.0"
    r = ecu.uds(bytes([0x19, 0x0A]))                  # 51 bytes: ISO-TP FF + CFs
    assert r[:3] == bytes([0x59, 0x0A, 0xFF]) and len(r) == 3 + 4 * 12
    assert ecu.uds(bytes([0x3E, 0x00])) == bytes([0x7E, 0x00])
    with pytest.raises(UdsError) as ei:
        ecu.uds(bytes([0x31, 0x01, 0x02, 0x03]))
    assert ei.value.nrc == 0x11
    with pytest.raises(UdsError) as ei:
        ecu.uds(bytes([0x14, 0x00, 0x00, 0x01]))
    assert ei.value.nrc == 0x31
    with pytest.raises(UdsError) as ei:
        ecu.snapshot("P1234")
    assert ei.value.nrc == 0x31


def test_clear_refused_while_moving_and_reset_reason(ecu):
    bench = Bench(ecu)
    bench.start(0.0, driver=safety_check.pedal(0))
    try:
        bench.apply(set_speed_kmh=50.0, mark=False)
        time.sleep(0.4)
        bench.wait_speed()
        with pytest.raises(UdsError) as ei:
            ecu.clear_dtcs()
        assert ei.value.nrc == 0x22                    # conditionsNotCorrect
        with pytest.raises(UdsError):
            ecu.ecu_reset()                            # not at standstill either
        bench.apply(set_speed_kmh=0.0, mark=False)
        time.sleep(0.1)
        bench.wait_speed()
        time.sleep(0.2)
        ecu.ecu_reset()
        b = ecu.wait_boot(3.0)
        assert b and b["reset_reason"] == "SOFTWARE"
    finally:
        bench.stop()


def test_dtc_survives_reset_with_operation_cycle_bits(ecu):
    bench = Bench(ecu)
    bench.start(0.0, driver=safety_check.pedal(0))
    try:
        time.sleep(0.5)
        ecu.clear_dtcs()
        ecu.link.send(0x7E0, b"O\x05")                 # overrun -> P0607
        assert bench.wait_until(lambda k, m: k == "st" and m["safety"] == "DEGRADED", 1.5)
        time.sleep(0.2)                                # let the overrun burst end
        d = {x["code"]: x for x in ecu.read_dtcs()}["P0607"]
        assert d["status"] & 0x01 and d["status"] & 0x08 and d["status"] & 0x80
        ecu.ecu_reset()                                # new operation cycle
        assert ecu.wait_boot(3.0)
        time.sleep(0.3)
        d = {x["code"]: x for x in ecu.read_dtcs()}["P0607"]
        assert not d["status"] & 0x01                  # TF cleared at cycle start
        assert d["status"] & 0x08 and d["status"] & 0x04 and d["status"] & 0x80   # CDTC PDTC WIR kept
        assert not d["status"] & 0x02                  # not failed this cycle
        assert not d["status"] & 0x40                  # overrun monitor already ran (every tick)
        assert ecu.safety_state()["state"] == "NORMAL" # recoverable fault, healed
    finally:
        bench.stop()


def test_hil_timeout_releases_injection(ecu):
    bench = Bench(ecu)
    bench.start(0.0, driver=safety_check.pedal(600))
    try:
        assert bench.wait_until(lambda k, m: k == "trq" and m["pedal_pm"] > 500, 2.0)
        bench.apply(fault=Fault(stop_hil=True), mark=True)
        t0 = bench.wait_mark()
        # sim's physical pedal is the sine sweep; injection flag must drop within ~110 ms
        t1 = bench.wait_until(lambda k, m: k == "trq" and not m["flags"] & 0x20, 1.0, after=t0)
        assert t1 is not None and t1 - t0 < 0.2
    finally:
        bench.stop()
