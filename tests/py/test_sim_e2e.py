"""End-to-end: real firmware in the host simulator over a virtual serial port,
driven by the same Python tools used with the UNO."""
import json
import os
import time

import pytest

from conftest import SIM
import bench
import link
import monitor
from protocol import Ecu
from scenarios import Inputs, Scenario
from sim_run import start_sim

pytestmark = pytest.mark.skipif(not os.path.exists(SIM), reason="make build/host/ecu_sim")


@pytest.fixture
def sim(tmp_path):
    procs = []

    def _start(*extra):
        port = str(tmp_path / ("ecu%d" % len(procs)))
        p = start_sim(SIM, port, list(extra))
        procs.append(p)
        return port, p

    yield _start
    for p in procs:
        p.terminate()
        p.wait()


def simcmd(proc, line):
    proc.stdin.write((line + "\n").encode())
    proc.stdin.flush()


def test_idle_measure_json(sim, tmp_path):
    # micros() starts 3 s before its 32-bit wrap to exercise wrap-around
    port, _ = sim("--micros-offset", str(0xFFFFFFFF - 3_000_000))
    out = tmp_path / "t.json"
    assert monitor.main(["--port", port, "--boot-wait", "0.3", "--sim", "measure",
                         "--duration", "4", "--out", str(out)]) == 0
    r = json.loads(out.read_text())
    assert [t["name"] for t in r["tasks"]] == ["rx", "in", "ctl", "tx", "cmd", "lcd", "hmi",
                                               "stat", "tlm", "ram", "hb"]
    assert r["scheduler"]["ticks"] > 250 and r["scheduler"]["missed_releases"] == 0


def test_calibration_persists(sim, tmp_path):
    ee = str(tmp_path / "ee.bin")
    port, proc = sim("--eeprom", ee, "--pedal", "0")
    ecu = Ecu(port, 0.3)

    def prompt(point, _):
        simcmd(proc, "p0" if point == "L" else "p1000")
        time.sleep(0.1)

    res = monitor.run_calibration(ecu, prompt)
    assert res["stored"]["cal"] == "EE" and 0.47 <= res["track2_to_track1_ratio"] <= 0.51
    simcmd(proc, "p-1")                          # moving pedal -> rejected capture
    assert ecu.diag("L", 3.0)["stable"] is False
    ecu.close()
    port2, _ = sim("--eeprom", ee)               # "power cycle"
    ecu = Ecu(port2, 0.3)
    info = ecu.info()
    assert info["cal"] == "EE" and info["t1_full"] == res["t1_full"]
    assert ecu.diag("D")["status"] == 0 and ecu.info()["cal"] == "DEF"
    assert ecu.diag("W")["status"] == 1          # NOCAP
    ecu.close()


def test_bus_clean_100hz_and_rtt(sim, tmp_path):
    port, _ = sim()
    out = tmp_path / "bus.json"
    assert bench.main(["--port", port, "--boot-wait", "0.3", "--sim", "bus", "--duration", "5",
                       "--out", str(out)]) == 0
    r = json.loads(out.read_text())
    m = r["mac"]
    for k in ("ECU_TrqReq_0x100", "ECU_Status_0x101"):
        c = m["ecu_frames_rx"][k]
        assert c["ok"] > 450 and c["crc_err"] == 0 and c["seq_err"] == 0
    assert 95 <= m["ecu_trq_rate_hz"] <= 105
    assert 95 <= r["ecu_rx_veh_speed_rate_hz"] <= 105
    assert r["ecu"]["ecu_rx_veh_speed"]["crc_err"] == 0
    assert r["ecu"]["ecu_rx_link"]["rx_queue_overflows"] == 0
    assert m["rtt"]["n"] > 300   # 4 s window after the reset at t=1 s and m["rtt"]["p50_ms"] < 25


def test_corrupt_frames_counted_and_speed_timeout(sim):
    port, _ = sim()
    ecu = Ecu(port, 0.3)
    tx = link.E2ETx(link.ID_VEH_SPEED)
    for k in range(50):                          # 0.5 s of good frames
        ecu.link.send(link.ID_VEH_SPEED, tx.protect(link.pack_veh_speed(5000, k)))
        time.sleep(0.01)
    assert ecu.diag("r")["status"] == 0
    for k in range(10):                          # 10 frames with a flipped payload bit
        d = bytearray(tx.protect(link.pack_veh_speed(5000, k)))
        d[2] ^= 0x01
        ecu.link.send(link.ID_VEH_SPEED, bytes(d))
        time.sleep(0.01)
    # bus silence: within 100 ms + 1 tick the ECU flags the speed signal invalid
    t_stop = time.perf_counter()
    item = ecu.link.wait_for(lambda it: it[0] >= t_stop and it[1] == link.ID_ECU_TRQ and
                             link.unpack_ecu_trq(it[2])["flags"] & link.TF_SPEED_INVAL, 1.0)
    ecu.link.drain()
    assert item is not None
    assert ecu.collect_stats()
    s = ecu.stats.summary()
    assert s["ecu_rx_veh_speed"]["crc_err"] == 10
    assert s["ecu_rx_link"]["speed_timeouts"] == 1
    assert item[0] - t_stop < 0.25               # 100 ms timeout after the last GOOD frame
    ecu.close()


class _Short(Scenario):
    def __init__(self):
        super().__init__("short", 12.0, 100.0)

    def metrics(self, log):
        return {"err": self._err_stats(self._window(log, 8.0, 12.0)),
                "state": log[-1]["cruise"]}


def test_hil_cruise_short(sim):
    port, _ = sim()
    ecu = Ecu(port, 0.3)
    scn = _Short()
    log, mac, _ = bench.Bench(ecu).run(scn.duration_s, scn.v0_kmh, driver=scn.inputs)
    m = scn.metrics(log)
    assert m["state"] == "ACTIVE"
    assert m["err"]["max_abs_kmh"] < 0.5
    assert mac["car_side_ecu_timeouts"] == 0
    assert abs(log[1]["torque_req"]) < 400       # no start-up spike (pre-roll)
    ecu.close()
