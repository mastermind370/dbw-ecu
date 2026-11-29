"""ECU diagnostic/debug protocol: tool commands and UDS over ISO-TP on
0x7E0/0x7E8, DBG_Stats decoding, and Ecu, the client used by monitor.py,
bench.py, diag.py and safety_check.py."""
from __future__ import annotations

import struct
import time

from link import (DTCS, ID_DBG_PEDAL, ID_DBG_STATS, ID_DIAG_REQ, ID_DIAG_RESP, RESET_REASONS,
                  SAFETY_STATES, FrameLink)
from serial_port import open_port

# Must match the task table order in firmware/dbw_ecu/src/app/app.cpp
TASK_NAMES = ["rx", "in", "ctl", "tx", "cmd", "lcd", "hmi", "stat", "tlm", "ram", "hb"]
CAL_ERRORS = {1: "NOCAP (capture L and H first)", 2: "VERIFY (EEPROM readback failed)",
              0x11: "track 1 endpoint out of range", 0x12: "track 2 endpoint out of range",
              0x13: "track 1 travel too small", 0x14: "track 2 travel too small",
              0x15: "tracks move in opposite directions", 0x16: "track 2 is not ~half of track 1"}


def u16(d, i):
    return d[i] | (d[i + 1] << 8)


def u32(d, i):
    return struct.unpack_from("<I", bytes(d), i)[0]


def decode_diag(d: bytes) -> dict:
    cmd, st = chr(d[0]), d[1]
    r = {"cmd": cmd, "status": st}
    if cmd == "B":
        r.update(version="%d.%d.%d" % (d[2], d[3], d[4]), stage=d[5],
                 cal="EE" if d[6] & 1 else "DEF", reset_reason=RESET_REASONS[(d[6] >> 1) & 3],
                 wdt_count=d[6] >> 3, n_tasks=d[7])
    elif cmd == "i":
        lo = u32(d, 2)
        r.update(t1_rest=lo & 0x3FF, t1_full=(lo >> 10) & 0x3FF, t2_rest=(lo >> 20) & 0x3FF,
                 t2_full=((lo >> 30) & 3) | (d[6] << 2), cal="EE" if d[7] else "DEF")
    elif cmd in "LH":
        r.update(avg1=u16(d, 2), avg2=u16(d, 4), stable=(st == 0))
    return r


class StatsCollector:
    """Keeps the newest value of every DBG_Stats mux entry."""

    def __init__(self):
        self.tasks = {}
        self.mux = {}
        self.mux_t = {}
        self.pedal = None

    def feed(self, fid: int, d: bytes, t: float | None = None) -> None:
        if fid == ID_DBG_PEDAL:
            self.pedal = {"raw1": u16(d, 0), "raw2": u16(d, 2), "pm1": u16(d, 4), "pm2": u16(d, 6)}
            return
        if fid != ID_DBG_STATS or len(d) != 8:
            return
        m = d[0]
        if m < 0x40:
            name = TASK_NAMES[m] if m < len(TASK_NAMES) else "t%d" % m
            self.tasks[m] = {"id": m, "name": name, "runs": u16(d, 6), "avg_us": u16(d, 2),
                             "max_us": u16(d, 4), "budget_viol": d[1]}
        else:
            self.mux[m] = bytes(d)
            self.mux_t[m] = t

    def complete(self) -> bool:
        return len(self.tasks) >= len(TASK_NAMES) and all(m in self.mux for m in range(0x40, 0x4A))

    def summary(self, period_us: int = 10000) -> dict:
        g = self.mux.get
        d40, d41, d42, d43 = g(0x40), g(0x41), g(0x42), g(0x43)
        sched = {}
        if d40 and d41 and d42:
            per_min, per_max = u16(d41, 3), u16(d41, 5)
            busy_avg, busy_max = u16(d42, 1), u16(d42, 3)
            sched = {
                "ticks": u32(d40, 1),
                "release_jitter_avg_us": u16(d40, 5), "release_jitter_max_us": u16(d41, 1),
                "period_min_us": per_min, "period_max_us": per_max,
                "period_jitter_pp_us": per_max - per_min,
                "period_max_dev_us": max(per_max - period_us, period_us - per_min),
                "busy_avg_us": busy_avg, "busy_max_us": busy_max,
                "cpu_load_avg_pct": round(100.0 * busy_avg / period_us, 2),
                "cpu_load_max_pct": round(100.0 * busy_max / period_us, 2),
                "missed_releases": u16(d42, 5), "overruns": d42[7],
            }
        out = {"tick_period_us": period_us, "scheduler": sched,
               "tasks": [self.tasks[i] for i in sorted(self.tasks)]}
        if d43:
            out.update(ram_free_min_bytes=u16(d43, 1), tx_drops=u16(d43, 3), uptime_s=u16(d43, 5))
        d44, d45, d46, d47, d48 = g(0x44), g(0x45), g(0x46), g(0x47), g(0x48)
        if d44 and d45 and d46:
            out["ecu_rx_veh_speed"] = {"ok": u32(d44, 1), "crc_err": u16(d44, 5), "seq_err": u16(d45, 1),
                                       "repeated": u16(d45, 3), "lost": u16(d45, 5), "bad_dlc": d45[7]}
            out["ecu_rx_link"] = {"framing_errors": u16(d46, 1), "speed_timeouts": u16(d46, 3),
                                  "rx_queue_overflows": u16(d46, 5)}
        if d47:
            out["ecu_rx_hil_driver"] = {"ok": u32(d47, 1), "errors": u16(d47, 5), "timeouts": d47[7]}
        if d48:
            out["ecu_tx_frames"] = u32(d48, 1)
            out["ecu_diag_requests"] = u16(d48, 5)
        d49 = g(0x49)
        if d49:
            out["safety"] = {"state": SAFETY_STATES[d49[1] & 3], "failed": dtc_mask_names(u16(d49, 2)),
                             "latched": dtc_mask_names(u16(d49, 4)),
                             "reset_reason": RESET_REASONS[d49[6] & 3], "wdt_count": d49[7]}
        return out


# ---- UDS / DTC helpers ----------------------------------------------------------
DTC_STATUS_BITS = ["TF", "TFTOC", "PDTC", "CDTC", "TNCSLC", "TFSLC", "TNCTOC", "WIR"]
NRC_NAMES = {0x11: "serviceNotSupported", 0x12: "subFunctionNotSupported",
             0x13: "incorrectMessageLength", 0x22: "conditionsNotCorrect", 0x31: "requestOutOfRange"}


class UdsError(Exception):
    def __init__(self, sid, nrc):
        super().__init__("UDS 0x%02X negative response 0x%02X (%s)" % (sid, nrc, NRC_NAMES.get(nrc, "?")))
        self.sid, self.nrc = sid, nrc


def dtc_mask_names(mask: int) -> list:
    return [DTCS[i][0] for i in range(len(DTCS)) if mask & (1 << i)]


def dtc_code_to_str(hi: int, lo: int) -> str:
    v = (hi << 8) | lo
    return "PCBU"[v >> 14] + "%X%03X" % ((v >> 12) & 3, v & 0xFFF)


def dtc_str_to_bytes(code: str) -> bytes:
    sysv = "PCBU".index(code[0].upper())
    v = (sysv << 14) | (int(code[1], 16) << 12) | int(code[2:], 16)
    return bytes([v >> 8, v & 0xFF, 0x00])


def status_bits(st: int) -> list:
    return [n for i, n in enumerate(DTC_STATUS_BITS) if st & (1 << i)]


def decode_ff(b: bytes) -> dict:
    raws = b[8] | (b[9] << 8) | (b[10] << 16)
    st = b[11]
    return {"uptime_s": u16(b, 0), "speed_kmh": u16(b, 2) / 100.0, "pedal_pm": u16(b, 4),
            "torque_nm": struct.unpack_from("<h", b, 6)[0], "raw1": raws & 0x3FF,
            "raw2": (raws >> 10) & 0x3FF, "safety": SAFETY_STATES[st & 3],
            "cruise": ["OFF", "STANDBY", "ACTIVE", "OVERRIDE"][(st >> 2) & 3],
            "brake": bool(st & 0x10), "hil_injection": bool(st & 0x20)}


class Ecu:
    """Connects to the ECU (real or simulated) and runs diagnostic commands."""

    def __init__(self, port_name: str, boot_wait: float = 3.0):
        self.port_name = port_name
        self.link = FrameLink(open_port(port_name, 115200))
        self.stats = StatsCollector()
        self.boot = None
        # Opening the port resets a real UNO (DTR): wait for its boot frame,
        # otherwise (simulator / no auto-reset) ask for info.
        self.boot = self.wait_boot(boot_wait)
        if self.boot is None:
            self.info()

    def wait_boot(self, timeout: float):
        item = self.link.wait_for(lambda it: it[2][0] == ord("B"), timeout, diag=True)
        if item:
            self.boot_t = item[0]
            return decode_diag(item[2])
        return None

    def diag(self, cmd: str, timeout: float = 2.0, expect: str | None = None, arg: int | None = None):
        self.link.send(ID_DIAG_REQ, bytes([ord(cmd)] + ([arg] if arg is not None else [])))
        want = ord(expect or cmd)
        item = self.link.wait_for(lambda it: it[2][0] == want, timeout, diag=True)
        return decode_diag(item[2]) if item else None

    # ---- UDS over ISO-TP ----
    def uds(self, req: bytes, timeout: float = 1.0, retries: int = 1) -> bytes:
        """Single-frame request, single- or multi-frame response (sends flow control).
        Retries on timeout (a request can be lost, e.g. RX overflow during an overrun).
        Raises UdsError on a negative response, TimeoutError on no response."""
        for attempt in range(retries + 1):
            try:
                return self._uds_once(req, timeout)
            except TimeoutError:
                if attempt == retries:
                    raise
        raise TimeoutError

    def _uds_once(self, req: bytes, timeout: float) -> bytes:
        if not 1 <= len(req) <= 7:
            raise ValueError("request must be 1..7 bytes")
        while True:   # drop stale ISO-TP frames
            try:
                self.link.rx_diag.get_nowait()
            except Exception:
                break
        self.link.send(ID_DIAG_REQ, bytes([len(req)]) + req + b"\xAA" * (7 - len(req)))
        is_tp = lambda it: it[2][0] < 0x30  # noqa: E731
        it = self.link.wait_for(is_tp, timeout, diag=True)
        if it is None:
            raise TimeoutError("no UDS response to %s" % req.hex())
        d = it[2]
        if d[0] >> 4 == 0:
            data = bytes(d[1:1 + (d[0] & 0x0F)])
        elif d[0] >> 4 == 1:
            total = ((d[0] & 0x0F) << 8) | d[1]
            data = bytearray(d[2:8])
            self.link.send(ID_DIAG_REQ, bytes([0x30, 0x00, 0x00]) + b"\xAA" * 5)  # FC: CTS, BS 0, STmin 0
            sn = 1
            while len(data) < total:
                it = self.link.wait_for(is_tp, timeout, diag=True)
                if it is None:
                    raise TimeoutError("ISO-TP consecutive frame missing")
                d = it[2]
                if d[0] != (0x20 | (sn & 0x0F)):
                    raise IOError("ISO-TP sequence error: got %02X expected %02X" % (d[0], 0x20 | sn))
                data += d[1:8]
                sn += 1
            data = bytes(data[:total])
        else:
            raise IOError("unexpected ISO-TP frame %s" % bytes(d).hex())
        if data[0] == 0x7F:
            raise UdsError(data[1], data[2])
        return data

    def read_dtcs(self, mask: int = 0xFF) -> list:
        r = self.uds(bytes([0x19, 0x02, mask]))
        out = []
        for i in range(3, len(r), 4):
            code = dtc_code_to_str(r[i], r[i + 1])
            out.append({"code": code, "status": r[i + 3], "bits": status_bits(r[i + 3]),
                        "text": dict(DTCS).get(code, "")})
        return out

    def dtc_count(self, mask: int = 0xFF) -> int:
        r = self.uds(bytes([0x19, 0x01, mask]))
        return (r[4] << 8) | r[5]

    def snapshot(self, code: str):
        r = self.uds(bytes([0x19, 0x04]) + dtc_str_to_bytes(code) + bytes([0x01]))
        out = {"code": dtc_code_to_str(r[2], r[3]), "status": r[5], "bits": status_bits(r[5])}
        if len(r) >= 10 + 12:
            out["freeze_frame"] = decode_ff(r[10:22])
        return out

    def clear_dtcs(self) -> None:
        self.uds(bytes([0x14, 0xFF, 0xFF, 0xFF]))

    def safety_state(self) -> dict:
        r = self.uds(bytes([0x22, 0xFD, 0x00]))
        d = r[3:]
        return {"state": SAFETY_STATES[d[0] & 3], "bto": bool(d[1] & 1), "mil": bool(d[1] & 2),
                "stop_latched": bool(d[1] & 4), "failed": dtc_mask_names(u16(d, 2)),
                "latched": dtc_mask_names(u16(d, 4)), "reset_reason": RESET_REASONS[d[6] & 3],
                "wdt_count": d[7]}

    def sw_version(self) -> str:
        return self.uds(bytes([0x22, 0xF1, 0x89]))[3:].decode()

    def ecu_reset(self) -> None:
        self.uds(bytes([0x11, 0x01]))

    def info(self):
        return self.diag("i")

    def pump(self, seconds: float, on_frame=None) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            item = self.link.wait_for(lambda it: True, max(0.0, end - time.monotonic()))
            if item is None:
                break
            self.stats.feed(item[1], item[2])
            if on_frame:
                on_frame(item)

    def collect_stats(self, timeout: float = 3.0) -> bool:
        self.stats = StatsCollector()
        end = time.monotonic() + timeout
        while time.monotonic() < end and not self.stats.complete():
            self.pump(0.1)
        return self.stats.complete()

    def close(self):
        self.link.close()
