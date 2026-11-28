"""Virtueller Sparki für Tests ohne Hardware — spricht exakt das gleiche Protokoll.

Simuliert einen Raum (4 m x 3 m + Innenkasten), Differential-Drive-Kinematik mit
1 % Schlupf (damit die Odometrie realistisch driftet und ICP etwas zu korrigieren hat),
breiten Ultraschall-Messkegel (Minimum über ±7°), Rauschen und gelegentliche Ausreißer.
"""
from __future__ import annotations

import math
import os
import random
import select
import struct
import threading

from .link import SimTransport
from .protocol import (CMD_MOVE, CMD_PING, CMD_SCAN, CMD_SET_SPEED, CMD_STOP,
                       MAX_RANGE_MM, NO_ECHO, RPL_LOG, RPL_MOVE_DONE,
                       RPL_PONG, RPL_SCAN, FrameDecoder, encode)

# Raum: Rechteck 4 m x 3 m um den Ursprung + Kasten innen
WALLS = [
    ((-2.0, -1.5), (2.0, -1.5)), ((2.0, -1.5), (2.0, 1.5)),
    ((2.0, 1.5), (-2.0, 1.5)), ((-2.0, 1.5), (-2.0, -1.5)),
    ((0.8, 0.2), (1.4, 0.2)), ((1.4, 0.2), (1.4, 0.8)),
    ((1.4, 0.8), (0.8, 0.8)), ((0.8, 0.8), (0.8, 0.2)),
]


def ray_range(px: float, py: float, ang: float) -> float:
    """Schnittpunkt des Strahls mit den Wänden, in m (max 4 m)."""
    dx, dy = math.cos(ang), math.sin(ang)
    best = MAX_RANGE_MM / 1000.0
    for (x1, y1), (x2, y2) in WALLS:
        ex, ey = x2 - x1, y2 - y1
        den = dx * ey - dy * ex
        if abs(den) < 1e-9:
            continue
        t = ((x1 - px) * ey - (y1 - py) * ex) / den
        u = ((x1 - px) * dy - (y1 - py) * dx) / den
        if t > 0 and 0.0 <= u <= 1.0 and t < best:
            best = t
    return best


class SimRobot:
    def __init__(self, mm_per_step: float = 0.03835, track_mm: float = 85.1):
        self.x, self.y, self.th = 0.0, 0.0, 0.0  # Ground Truth
        self.mm_per_step = mm_per_step
        self.track_mm = track_mm

    def handle(self, frame) -> list[bytes]:
        if frame.type == CMD_PING:
            return [encode(RPL_PONG, frame.seq, struct.pack("<I", 1234))]
        if frame.type == CMD_MOVE:
            l, r, _speed = struct.unpack("<iiB", frame.payload)
            self._drive(l, r)
            return [encode(RPL_MOVE_DONE, frame.seq, struct.pack("<ii", l, r))]
        if frame.type == CMD_SCAN:
            a_min, a_max, step, samples = struct.unpack("<bbBB", frame.payload)
            ranges = []
            a = a_min
            while a <= a_max:
                rs = sorted(self._ping(a + random.gauss(0, 0.5)) for _ in range(samples))
                ranges.append(rs[len(rs) // 2])  # Median wie in der Firmware
                a += step
            payload = struct.pack("<bBB", a_min, step, len(ranges))
            payload += struct.pack(f"<{len(ranges)}H", *ranges)
            return [encode(RPL_SCAN, frame.seq, payload)]
        if frame.type == CMD_STOP:
            return [encode(RPL_LOG, frame.seq, b"stop")]
        if frame.type == CMD_SET_SPEED:
            return [encode(RPL_LOG, frame.seq, b"ok")]
        return [encode(RPL_LOG, frame.seq, b"unbekannter Befehl")]

    def _drive(self, l_steps: int, r_steps: int) -> None:
        l = l_steps * random.gauss(1.0, 0.003)  # 0.3 % Schlupf -> Odometrie driftet leicht
        r = r_steps * random.gauss(1.0, 0.003)
        ds = (l + r) / 2.0 * self.mm_per_step / 1000.0
        dth = (r - l) * self.mm_per_step / self.track_mm
        thm = self.th + dth / 2.0
        self.x += ds * math.cos(thm)
        self.y += ds * math.sin(thm)
        self.th += dth

    def _ping(self, angle_deg: float) -> int:
        ang = self.th + math.radians(angle_deg)
        r = min(ray_range(self.x, self.y, ang + math.radians(d))
                for d in (-7, -4, 0, 4, 7))  # breiter Messkegel
        r += random.gauss(0, 0.005)
        if random.random() < 0.02:
            r = random.uniform(3.0, 4.0)      # Ausreißer (spiegelnde Fläche)
        r = max(0.02, min(r, MAX_RANGE_MM / 1000.0))
        return int(r * 1000)


def open_sim() -> tuple[SimTransport, SimRobot]:
    """Startet den Sim-Roboter an einem PTY; Rückgabe (Transport, Roboter)."""
    import tty
    master, slave = os.openpty()
    tty.setraw(slave)  # sonst frisst der Terminal-Treiber Binärdaten (EOT/ETX/ECHO ...)
    tty.setraw(master)
    robot = SimRobot()
    stop = threading.Event()

    def loop() -> None:
        dec = FrameDecoder()
        while not stop.is_set():
            r, _, _ = select.select([master], [], [], 0.05)
            if not r:
                continue
            try:
                data = os.read(master, 4096)
            except OSError:
                break
            if not data:
                continue
            for f in dec.feed(data):
                for reply in robot.handle(f):
                    try:
                        os.write(master, reply)
                    except OSError:
                        return

    threading.Thread(target=loop, daemon=True).start()
    return SimTransport(slave), robot
