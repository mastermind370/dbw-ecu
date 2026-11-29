"""Serial port access: pyserial if installed, else a raw POSIX tty fallback.

Both expose: write(bytes), read_some() -> bytes (waits up to `timeout`),
reset_input_buffer(), close(). The fallback lets the tools run against the
simulated ECU's virtual port on machines without pyserial.
"""
from __future__ import annotations

import glob
import os
import select
import sys

PORT_PATTERNS = [
    "/dev/cu.usbmodem*",      # UNO with ATmega16U2 USB chip
    "/dev/cu.usbserial*",     # CH340 / FTDI clones
    "/dev/cu.wchusbserial*",  # CH340 with the WCH driver
    "/dev/ttyACM*",
    "/dev/ttyUSB*",
]


def find_port() -> str | None:
    for pat in PORT_PATTERNS:
        hits = sorted(glob.glob(pat))
        if hits:
            return hits[0]
    return None


class _PySerialPort:
    def __init__(self, path: str, baud: int, timeout: float):
        import serial

        self.s = serial.Serial(path, baud, timeout=timeout)

    def write(self, data: bytes) -> int:
        return self.s.write(data)

    def read_some(self) -> bytes:
        n = self.s.in_waiting
        return self.s.read(n if n > 0 else 1)

    def reset_input_buffer(self) -> None:
        self.s.reset_input_buffer()

    def close(self) -> None:
        self.s.close()


class _PosixPort:
    def __init__(self, path: str, baud: int, timeout: float):
        import termios
        import tty

        self._termios = termios
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        tty.setraw(self.fd)
        attrs = termios.tcgetattr(self.fd)
        speed = getattr(termios, "B%d" % baud, termios.B115200)
        attrs[4] = attrs[5] = speed
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        self.timeout = timeout
        self._closed = False

    def write(self, data: bytes) -> int:
        n = 0
        while n < len(data):
            try:
                n += os.write(self.fd, data[n:])
            except BlockingIOError:
                select.select([], [self.fd], [], 0.01)
        return n

    def read_some(self) -> bytes:
        if self._closed:
            raise OSError("closed")
        r, _, _ = select.select([self.fd], [], [], self.timeout)
        if not r:
            return b""
        try:
            return os.read(self.fd, 4096)
        except BlockingIOError:
            return b""

    def reset_input_buffer(self) -> None:
        self._termios.tcflush(self.fd, self._termios.TCIFLUSH)

    def close(self) -> None:
        if not self._closed:
            self._closed = True
            os.close(self.fd)


def open_port(path: str, baud: int = 115200, timeout: float = 0.05):
    try:
        import serial  # noqa: F401

        return _PySerialPort(path, baud, timeout)
    except ImportError:
        print("note: pyserial not installed, using POSIX fallback", file=sys.stderr)
        return _PosixPort(path, baud, timeout)
