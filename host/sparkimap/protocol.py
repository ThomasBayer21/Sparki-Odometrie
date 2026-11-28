"""Binäres Frame-Protokoll Sparki (ATmega) <-> Host (Laptop). Details: docs/protocol.md.

Frame-Layout (little-endian):
  [0]      SYNC = 0xA5
  [1]      TYPE
  [2]      SEQ   (Echo der Anfrage-Sequenz, damit Antworten zugeordnet werden)
  [3]      LEN   (Payload-Länge, 0..255)
  [4..]    PAYLOAD
  [letztes] CRC8 (Poly 0x07, Init 0x00) über TYPE, SEQ, LEN, PAYLOAD
"""
from __future__ import annotations

from dataclasses import dataclass

SYNC = 0xA5

# Host -> Sparki
CMD_PING = 0x01       # Payload: -                     -> RPL_PONG
CMD_MOVE = 0x02       # int32 left_steps, int32 right_steps (negativ = rückwärts), uint8 speed_pct
CMD_SCAN = 0x03       # int8 a_min, int8 a_max, uint8 step_deg, uint8 samples
CMD_STOP = 0x04       # Motoren sofort stoppen
CMD_SET_SPEED = 0x05  # uint8 speed_pct (0..100)
CMD_SET_BAUD = 0x06   # uint32 baud — Serial1 (BT) zur Laufzeit umstellen

# Sparki -> Host
RPL_PONG = 0x81       # uint32 uptime_ms
RPL_MOVE_DONE = 0x82  # int32 left_steps, int32 right_steps (tatsächlich gefahren)
RPL_SCAN = 0x83       # int8 a_min, uint8 step, uint8 count, count * uint16 range_mm
RPL_LOG = 0x84        # uint8 len, UTF-8 Debug-Text
RPL_ERR = 0x85        # uint8 fehlercode
RPL_ACK = 0x86        # leer — einfache Bestätigung

NO_ECHO = 0xFFFF      # Ultraschall: kein Echo empfangen
MAX_RANGE_MM = 4000   # 4 m = maximale sinnvolle Reichweite


def crc8(data: bytes, crc: int = 0x00) -> int:
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


@dataclass
class Frame:
    type: int
    seq: int
    payload: bytes


def encode(type_: int, seq: int, payload: bytes = b"") -> bytes:
    if len(payload) > 255:
        raise ValueError("Payload > 255 Bytes")
    body = bytes([type_, seq, len(payload)]) + payload
    return bytes([SYNC]) + body + bytes([crc8(body)])


class FrameDecoder:
    """Resynchronisierender Decoder: kaputte Frames fliegen per CRC-Prüfung raus."""

    def __init__(self) -> None:
        self._buf = bytearray()

    def feed(self, data: bytes) -> list[Frame]:
        self._buf += data
        frames: list[Frame] = []
        while True:
            try:
                i = self._buf.index(SYNC)
            except ValueError:
                self._buf.clear()
                return frames
            if i > 0:
                del self._buf[:i]
            if len(self._buf) < 4:
                return frames
            length = self._buf[3]
            total = 5 + length
            if len(self._buf) < total:
                return frames
            body = bytes(self._buf[1:4 + length])
            crc = self._buf[4 + length]
            del self._buf[:total]
            if crc8(body) != crc:
                continue  # korrupt -> nächstes SYNC suchen
            frames.append(Frame(body[0], body[1], body[3:]))
