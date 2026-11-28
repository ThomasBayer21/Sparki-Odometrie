"""Transport + Frame-Link zum Sparki.

Drei Transport-Optionen:
  - SerialTransport:  pyserial über /dev/rfcomm0 (Linux, nach `rfcomm bind`) oder COMx (Windows)
  - BTSocketTransport: nativer Linux-Bluetooth-RFCOMM-Socket (AF_BLUETOOTH), braucht kein rfcomm-Device
  - SimTransport:      virtueller Sparki am PTY (Tests ohne Hardware)
"""
from __future__ import annotations

import socket
import struct
import time

from .protocol import (CMD_MOVE, CMD_PING, CMD_SCAN, CMD_SET_BAUD, CMD_SET_SPEED,
                       CMD_STOP, RPL_ACK, RPL_ERR, RPL_LOG, RPL_MOVE_DONE,
                       RPL_PONG, RPL_SCAN, Frame, FrameDecoder, encode)
from .scan import Scan


class SerialTransport:
    def __init__(self, port: str, baud: int = 115200, timeout: float = 0.1):
        import serial
        self.ser = serial.Serial(port, baud, timeout=timeout)

    def write(self, data: bytes) -> None:
        self.ser.write(data)

    def read(self, timeout: float) -> bytes:
        # WICHTIG: ser.read(4096) würde bis 4096 Bytes ODER Timeout blockieren.
        # Erst 1 Byte mit Timeout lesen, dann den Rest sofort ziehen.
        self.ser.timeout = timeout
        b = self.ser.read(1)
        if not b:
            return b""
        n = self.ser.in_waiting
        return b + (self.ser.read(n) if n else b"")

    def close(self) -> None:
        self.ser.close()


class BTSocketTransport:
    """Direkter RFCOMM-Socket zur BT-MAC des Sparki (Kanal 1 = SPP)."""

    def __init__(self, addr: str, channel: int = 1, timeout: float = 0.1,
                 connect_timeout: float = 10.0):
        self.sock = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM,
                                  socket.BTPROTO_RFCOMM)
        self.sock.settimeout(connect_timeout)  # RFCOMM-Connect dauert Sekunden
        self.sock.connect((addr, channel))
        self.sock.settimeout(timeout)

    def write(self, data: bytes) -> None:
        self.sock.sendall(data)

    def read(self, timeout: float) -> bytes:
        self.sock.settimeout(timeout)
        try:
            return self.sock.recv(4096)
        except socket.timeout:
            return b""

    def close(self) -> None:
        self.sock.close()


class SimTransport:
    """Gegenstelle des Simulators (PTY-Slave)."""

    def __init__(self, fd: int):
        self.fd = fd

    def write(self, data: bytes) -> None:
        import os
        os.write(self.fd, data)

    def read(self, timeout: float) -> bytes:
        import os
        import select
        r, _, _ = select.select([self.fd], [], [], timeout)
        if not r:
            return b""
        try:
            return os.read(self.fd, 4096)
        except OSError:
            return b""

    def close(self) -> None:
        import os
        os.close(self.fd)


class Link:
    """Frame-Link mit Sequenznummern, Timeout und einem Retry pro Request."""

    def __init__(self, transport, on_log=None):
        self.t = transport
        self.dec = FrameDecoder()
        self.seq = 0
        self.on_log = on_log or (lambda msg: print(f"[sparki] {msg}"))

    def _next_seq(self) -> int:
        self.seq = (self.seq + 1) & 0xFF
        return self.seq

    def send(self, type_: int, payload: bytes = b"") -> int:
        seq = self._next_seq()
        self.t.write(encode(type_, seq, payload))
        return seq

    def recv_frame(self, timeout: float = 1.0) -> Frame | None:
        """Ein Frame liefern; LOG/ERR werden nebenbei ausgegeben."""
        deadline = time.time() + timeout
        while True:
            remaining = deadline - time.time()
            if remaining <= 0:
                return None
            data = self.t.read(remaining)
            if not data:
                continue
            for f in self.dec.feed(data):
                if f.type == RPL_LOG:
                    self.on_log(f.payload.decode("utf-8", "replace"))
                elif f.type == RPL_ERR:
                    self.on_log(f"ERR code={f.payload[0] if f.payload else '?'}")
                else:
                    return f

    def request(self, type_: int, payload: bytes, expect: int,
                timeout: float = 5.0, retries: int = 2) -> Frame | None:
        for _ in range(retries + 1):
            seq = self._next_seq()
            self.t.write(encode(type_, seq, payload))
            deadline = time.time() + timeout
            while time.time() < deadline:
                f = self.recv_frame(max(deadline - time.time(), 0.01))
                if f is None:
                    break
                if f.type == expect and f.seq == seq:
                    return f
        return None

    # --- High-Level-Befehle ---
    def ping(self, timeout: float = 2.0) -> int | None:
        f = self.request(CMD_PING, b"", RPL_PONG, timeout)
        return struct.unpack("<I", f.payload)[0] if f else None

    def move(self, left_steps: int, right_steps: int, speed_pct: int = 40,
             timeout: float = 30.0) -> tuple[int, int] | None:
        """Fährt beide Räder um die angegebene Schrittzahl; blockiert bis fertig."""
        payload = struct.pack("<iiB", left_steps, right_steps, speed_pct)
        f = self.request(CMD_MOVE, payload, RPL_MOVE_DONE, timeout)
        if f is None or len(f.payload) < 8:
            return None
        return struct.unpack("<ii", f.payload[:8])

    def scan(self, a_min: int, a_max: int, step_deg: int, samples: int = 5,
             timeout: float = 90.0) -> Scan | None:
        """Servo-Sweep a_min..a_max in step_deg-Schritten, Median aus `samples` Messungen."""
        payload = struct.pack("<bbBB", a_min, a_max, step_deg, samples)
        f = self.request(CMD_SCAN, payload, RPL_SCAN, timeout)
        if f is None or len(f.payload) < 3:
            return None
        a0, step, count = struct.unpack("<bBB", f.payload[:3])
        ranges = list(struct.unpack(f"<{count}H", f.payload[3:3 + 2 * count]))
        return Scan([a0 + i * step for i in range(count)], ranges)

    def stop(self) -> None:
        self.send(CMD_STOP)

    def set_baud(self, baud: int, timeout: float = 3.0) -> bool:
        """Serial1 (BT) auf andere Baudrate umstellen — z. B. um das Modul zu finden."""
        f = self.request(CMD_SET_BAUD, struct.pack("<I", baud), RPL_ACK, timeout)
        return f is not None

    def set_speed(self, speed_pct: int) -> None:
        self.send(CMD_SET_SPEED, struct.pack("<B", speed_pct))

    def close(self) -> None:
        self.t.close()
