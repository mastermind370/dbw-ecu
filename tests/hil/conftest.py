"""HIL pytest suite: runs against the real UNO (--port) or the simulator (--sim-binary)."""
import os
import sys
import time

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, "tools"))


def pytest_addoption(parser):
    parser.addoption("--port", default=None, help="ECU serial port (real UNO)")
    parser.addoption("--sim-binary", default=None, help="path to build/host/ecu_sim")


@pytest.fixture(scope="session")
def cx(request, tmp_path_factory):
    from bench import Bench
    from protocol import Ecu
    from safety_check import Ctx, pedal
    port, proc = request.config.getoption("--port"), None
    sim = request.config.getoption("--sim-binary")
    if sim:
        from sim_run import start_sim
        port = str(tmp_path_factory.mktemp("hil") / "ecu")
        proc = start_sim(sim, port, [])
    if not port:
        pytest.skip("give --port /dev/cu.usbmodemXXXX or --sim-binary build/host/ecu_sim")
    ecu = Ecu(port, 0.5 if sim else 3.0)
    cal = ecu.info()
    assert cal and cal["cal"] == "EE", "ECU needs a stored calibration (make calibrate)"
    bench = Bench(ecu)
    bench.start(0.0, driver=pedal(0))
    time.sleep(0.8)
    yield Ctx(ecu, bench, cal)
    bench.stop()
    ecu.close()
    if proc:
        proc.terminate()
        proc.wait()
