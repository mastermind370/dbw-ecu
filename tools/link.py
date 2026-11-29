"""CAN-style frames over UART: Python mirror of frame.c, e2e.c and msgs.c,
plus FrameLink, a serial transport with a reader thread that timestamps every
frame on arrival (time.perf_counter)."""
from __future__ import annotations

import queue
import struct
import threading
import time

FLAG, ESC, XOR = 0x7E, 0x7D, 0x20

ID_ECU_TRQ, ID_ECU_STATUS = 0x100, 0x101
ID_VEH_SPEED, ID_HIL_DRIVER = 0x200, 0x210
ID_DIAG_REQ, ID_DIAG_RESP = 0x7E0, 0x7E8
ID_DBG_STATS, ID_DBG_PEDAL = 0x7F0, 0x7F1

TF_BRAKE, TF_PEDAL_FAULT, TF_SPEED_INVAL, TF_PEDAL_OVR, TF_LAMPCHK, TF_CAL_DEF = 0x04, 0x08, 0x10, 0x20, 0x40, 0x80
SF_T1_OOR, SF_T2_OOR, SF_SET, SF_CANCEL, SF_BRAKE_PHYS = 0x01, 0x02, 0x04, 0x08, 0x10
HF_PEDAL_OVR, HF_BRAKE, HF_SET, HF_CANCEL, HF_RAW_OVR = 0x01, 0x02, 0x04, 0x08, 0x10
CRUISE_STATES = ["OFF", "STANDBY", "ACTIVE", "OVERRIDE"]
SAFETY_STATES = ["NORMAL", "DEGRADED", "SAFE_STOP", "?"]
RESET_REASONS = ["POWER_ON", "EXTERNAL", "WATCHDOG", "SOFTWARE"]
# DTC table, same order as firmware dtc.h
DTCS = [("P2122", "APP track 1 circuit low"), ("P2123", "APP track 1 circuit high"),
        ("P2127", "APP track 2 circuit low"), ("P2128", "APP track 2 circuit high"),
        ("P2138", "APP track 1/2 correlation"), ("P2299", "brake/accelerator override (BTO)"),
        ("U0121", "lost communication: vehicle speed (ABS)"),
        ("U0415", "invalid data: vehicle speed (E2E)"),
        ("P0501", "vehicle speed implausible"), ("P0606", "processor fault: watchdog reset"),
        ("P0607", "scheduler overrun"), ("P062F", "EEPROM calibration invalid")]


# ---- CRC-8 SAE J1850 ------------------------------------------------------
def crc8_update(crc: int, data: bytes) -> int:
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def crc8_j1850(data: bytes) -> int:
    return crc8_update(0xFF, data) ^ 0xFF


# ---- framing ------------------------------------------------------------------
def encode(fid: int, data: bytes) -> bytes:
    raw = bytes([(fid >> 8) & 0x07, fid & 0xFF, len(data)]) + bytes(data)
    out = bytearray([FLAG])
    for b in raw:
        if b in (FLAG, ESC):
            out += bytes([ESC, b ^ XOR])
        else:
            out.append(b)
    out.append(FLAG)
    return bytes(out)


class Decoder:
    """Byte-at-a-time decoder, same rules as frame.c."""

    def __init__(self):
        self.buf = bytearray()
        self.esc = False
        self.discard = False
        self.errors = 0

    def feed(self, data: bytes):
        frames = []
        for b in data:
            if b == FLAG:
                if self.esc or (not self.discard and 0 < len(self.buf) < 3):
                    self.errors += 1
                elif not self.discard and len(self.buf) >= 3:
                    fid = (self.buf[0] << 8) | self.buf[1]
                    dlc = self.buf[2]
                    if dlc > 8 or fid > 0x7FF or len(self.buf) != 3 + dlc:
                        self.errors += 1
                    else:
                        frames.append((fid, bytes(self.buf[3:])))
                self.buf.clear()
                self.esc = self.discard = False
                continue
            if self.discard:
                continue
            if self.esc:
                self.esc = False
                b ^= XOR
                if b not in (FLAG, ESC):
                    self.errors += 1
                    self.discard = True
                    continue
            elif b == ESC:
                self.esc = True
                continue
            if len(self.buf) >= 11:
                self.errors += 1
                self.discard = True
                continue
            self.buf.append(b)
        return frames


# ---- E2E (Profile-1 style) -------------------------------------------------------
def e2e_crc(data_id: int, data: bytes) -> int:
    return crc8_update(0xFF, bytes([data_id & 0xFF, data_id >> 8]) + bytes(data[1:])) ^ 0xFF


class E2ETx:
    def __init__(self, data_id: int):
        self.data_id = data_id
        self.counter = 0

    def protect(self, data: bytes) -> bytes:
        d = bytearray(data)
        d[1] = (d[1] & 0xF0) | (self.counter & 0x0F)
        d[0] = e2e_crc(self.data_id, d)
        self.counter = (self.counter + 1) % 15
        return bytes(d)


class E2ERx:
    def __init__(self, data_id: int, dlc: int = 8, max_delta: int = 2):
        self.data_id, self.dlc, self.max_delta = data_id, dlc, max_delta
        self.init = False
        self.last = 0
        self.reset_counts()

    def reset_counts(self):
        self.ok = self.crc_err = self.seq_err = self.repeated = self.lost = self.bad_dlc = 0

    def check(self, data: bytes) -> bool:
        if len(data) != self.dlc:
            self.bad_dlc += 1
            return False
        if e2e_crc(self.data_id, data) != data[0]:
            self.crc_err += 1
            return False
        ctr = data[1] & 0x0F
        if ctr >= 15:
            self.seq_err += 1
            return False
        if not self.init:
            self.init, self.last = True, ctr
            self.ok += 1
            return True
        delta = (ctr - self.last) % 15
        self.last = ctr
        if delta == 0:
            self.repeated += 1
            return False
        if delta > self.max_delta:
            self.seq_err += 1
            return False
        self.ok += 1
        self.lost += delta - 1
        return True

    def counts(self) -> dict:
        return {"ok": self.ok, "crc_err": self.crc_err, "seq_err": self.seq_err,
                "repeated": self.repeated, "lost": self.lost, "bad_dlc": self.bad_dlc}


# ---- messages (mirror of msgs.c) -------------------------------------------------
def pack_veh_speed(speed_c: int, ping: int, flags: int = 0) -> bytes:
    return struct.pack("<BBHBBH", 0, 0, max(0, min(0xFFFF, speed_c)), ping & 0xFF, flags & 0xFF, 0)


def pack_hil_driver(a: int, bits: int, b: int = 0) -> bytes:
    """a = pedal permille (HF_PEDAL_OVR) or raw track 1 (HF_RAW_OVR); b = raw track 2."""
    return struct.pack("<BBHBHB", 0, 0, max(0, min(0xFFFF, a)), bits & 0xFF, max(0, min(0xFFFF, b)), 0)


def unpack_ecu_trq(d: bytes) -> dict:
    _, _, torque, pedal, flags, thr = struct.unpack("<BBhHBB", d)
    return {"torque_nm": torque, "pedal_pm": pedal, "flags": flags, "throttle_pct": thr,
            "cruise": CRUISE_STATES[flags & 3]}


def unpack_ecu_status(d: bytes) -> dict:
    sb = d[5]
    return {"set_kmh": d[2], "ping_echo": d[3], "ping_dwell_ms": d[4] / 10.0,
            "safety": SAFETY_STATES[sb & 3], "bto": bool(sb & 0x04), "mil": bool(sb & 0x08),
            "reset_reason": RESET_REASONS[(sb >> 4) & 3], "in_flags": d[6],
            "last_dtc": DTCS[d[7] - 1][0] if 0 < d[7] <= len(DTCS) else None}


# ---- transport ----------------------------------------------------------------------
class FrameLink:
    """Serial port + reader thread. Received frames: (t_rx, id, data) in self.rx,
    except diagnostic responses (0x7E8), which go to self.rx_diag so a tester
    can talk to the ECU while another thread runs the vehicle loop."""

    def __init__(self, port):
        self.port = port
        self.dec = Decoder()
        self.rx = queue.Queue()
        self.rx_diag = queue.Queue()
        self.bytes_in = 0
        self._stop = threading.Event()
        self._wlock = threading.Lock()
        self._thr = threading.Thread(target=self._reader, daemon=True)
        self._thr.start()

    def _reader(self):
        while not self._stop.is_set():
            try:
                data = self.port.read_some()
            except Exception:  # port closed
                break
            if not data:
                continue
            t = time.perf_counter()
            self.bytes_in += len(data)
            for fid, payload in self.dec.feed(data):
                (self.rx_diag if fid == ID_DIAG_RESP else self.rx).put((t, fid, payload))

    def send(self, fid: int, data: bytes) -> float:
        wire = encode(fid, data)
        with self._wlock:
            t = time.perf_counter()
            self.port.write(wire)
        return t

    def drain(self):
        out = []
        while True:
            try:
                out.append(self.rx.get_nowait())
            except queue.Empty:
                return out

    def wait_for(self, pred, timeout: float, diag: bool = False):
        q = self.rx_diag if diag else self.rx
        end = time.monotonic() + timeout
        while True:
            left = end - time.monotonic()
            if left <= 0:
                return None
            try:
                item = q.get(timeout=left)
            except queue.Empty:
                return None
            if pred(item):
                return item

    def close(self):
        self._stop.set()
        self._thr.join(timeout=1.0)
        self.port.close()
