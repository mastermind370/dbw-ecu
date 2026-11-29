"""Python bus implementation (tools/link.py) vs the firmware C code."""
import random
import subprocess

import pytest

from conftest import SIL_LIB, VECTORS
import link
from parse_build import parse
from protocol import decode_diag

import os


@pytest.mark.skipif(not os.path.exists(VECTORS), reason="make build/host/frame_vectors")
def test_wire_bytes_identical_to_firmware():
    lines = subprocess.check_output([VECTORS], text=True).split("\n")
    c = [l.split() for l in lines if l]
    tx = link.E2ETx(link.ID_VEH_SPEED)
    py = []
    for k in range(17):
        py.append(("veh_speed", link.encode(link.ID_VEH_SPEED,
                                            tx.protect(link.pack_veh_speed(10000 + 37 * k, 0x7E, 1)))))
    import struct
    trq = struct.pack("<BBhHBB", 0, 0, -80, 1000, 0x7D, 42)
    py.append(("ecu_trq", link.encode(link.ID_ECU_TRQ, link.E2ETx(link.ID_ECU_TRQ).protect(trq))))
    py.append(("hil_driver", link.encode(link.ID_HIL_DRIVER, link.E2ETx(link.ID_HIL_DRIVER).protect(
        link.pack_hil_driver(125, link.HF_PEDAL_OVR | link.HF_SET)))))
    py.append(("diag", link.encode(link.ID_DIAG_REQ, b"r")))
    assert len(c) == len(py)
    for (cn, chex), (pn, pb) in zip(c, py):
        assert cn == pn
        assert chex == pb.hex().upper()


def test_crc_check_value():
    assert link.crc8_j1850(b"123456789") == 0x4B


def test_decoder_fuzz_never_crashes_and_resyncs():
    rnd = random.Random(1)
    frames = [(rnd.randrange(0x800), bytes(rnd.randrange(256) for _ in range(rnd.randrange(9))))
              for _ in range(300)]
    stream = bytearray()
    for fid, d in frames:
        stream += link.encode(fid, d)
    dec = link.Decoder()
    assert dec.feed(bytes(stream)) == frames
    # corrupt 2 % of the bytes: decoder must not crash, valid frames still come through
    bad = bytearray(stream)
    for i in rnd.sample(range(len(bad)), len(bad) // 50):
        bad[i] = rnd.randrange(256)
    dec2 = link.Decoder()
    got = dec2.feed(bytes(bad))
    assert len(got) > 150 and dec2.errors > 0


def test_e2e_rx_classification():
    tx, rx = link.E2ETx(0x200), link.E2ERx(0x200)
    f = [tx.protect(link.pack_veh_speed(i, i)) for i in range(40)]
    assert all(rx.check(x) for x in f[:20])
    assert not rx.check(f[19])                     # repeated
    assert rx.check(f[21])                         # one lost
    assert not rx.check(f[25])                     # 3 lost -> wrong sequence
    bad = bytearray(f[26]); bad[3] ^= 1
    assert not rx.check(bytes(bad))
    assert rx.counts() == {"ok": 21, "crc_err": 1, "seq_err": 1, "repeated": 1, "lost": 1, "bad_dlc": 0}


@pytest.mark.skipif(not os.path.exists(SIL_LIB), reason="make build/host/libdbw_sil.so")
def test_python_pedal_map_mirror_matches_firmware():
    from scenarios import pedal_map
    from sil import SilEcu
    ecu = SilEcu(SIL_LIB)
    for pm in range(0, 1001, 50):
        for v in (0, 5, 17, 33, 61, 99.5, 120, 155, 200):
            assert abs(pedal_map(pm, v) - ecu.pedal_map(pm, int(v * 100))) <= 1.0


def test_decode_diag_and_build_parse():
    b = decode_diag(bytes([ord("B"), 0, 0, 3, 0, 3, 1 | (2 << 1) | (1 << 3), 11]))
    assert (b["version"], b["cal"], b["reset_reason"], b["wdt_count"]) == ("0.3.0", "EE", "WATCHDOG", 1)
    lo = 86 | (937 << 10) | (42 << 20) | ((459 & 3) << 30)
    d = bytes([ord("i"), 0]) + lo.to_bytes(4, "little") + bytes([459 >> 2, 1])
    assert decode_diag(d) == {"cmd": "i", "status": 0, "t1_rest": 86, "t1_full": 937,
                              "t2_rest": 42, "t2_full": 459, "cal": "EE"}
    r = parse("Sketch uses 9876 bytes (30%) of program storage space. Maximum is 32256 bytes.\n"
              "Global variables use 712 bytes (34%) of dynamic memory, leaving 1336 bytes for local "
              "variables. Maximum is 2048 bytes.\n")
    assert r["flash_used_bytes"] == 9876 and r["ram_static_bytes"] == 712
