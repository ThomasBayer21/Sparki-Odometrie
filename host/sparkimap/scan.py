"""Ein Scan = rotierende Ultraschall-Abtastung (Servo-Winkel + Entfernung)."""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .protocol import MAX_RANGE_MM, NO_ECHO


@dataclass
class Scan:
    angles_deg: list[float]  # Servo-Winkel relativ zur Fahrtrichtung, 0 = geradeaus
    ranges_mm: list[int]     # Entfernung in mm, NO_ECHO = kein Echo

    def points_robot_frame(self) -> np.ndarray:
        """Gültige Messpunkte im Roboter-KS (x = vorwärts, y = links), in m."""
        pts = []
        for a, r in zip(self.angles_deg, self.ranges_mm):
            if r == NO_ECHO or r > MAX_RANGE_MM:
                continue
            rad = math.radians(a)
            pts.append((r / 1000.0 * math.cos(rad), r / 1000.0 * math.sin(rad)))
        return np.array(pts, dtype=float).reshape(-1, 2)

    def world_points(self, pose) -> np.ndarray:
        """Messpunkte im Welt-KS bei gegebener Pose."""
        pts = self.points_robot_frame()
        if len(pts) == 0:
            return pts
        c, s = math.cos(pose.theta), math.sin(pose.theta)
        rot = np.array([[c, -s], [s, c]])
        return pts @ rot.T + np.array([pose.x, pose.y])
