"""Occupancy Grid mit Log-Odds-Update (Thrun, Probabilistic Robotics, Kap. 4.2).

Jede Messung wird als Strahl vom Roboter zum Messpunkt eingetragen:
freie Zellen entlang des Strahls senken die Belegt-Wahrscheinlichkeit,
die Endzelle erhöht sie. Clamping hält die Log-Odds in [-5, 5].
"""
from __future__ import annotations

import math

import numpy as np

L_OCC = math.log(0.7 / 0.3)    # p_occ = 0.7
L_FREE = math.log(0.3 / 0.7)   # p_free = 0.3
L_MIN, L_MAX = -5.0, 5.0
MAX_RAY_M = 4.0                # bis wohin ein Strahl eingetragen wird


class OccupancyGrid:
    def __init__(self, size_m: float = 20.0, res_m: float = 0.05):
        self.res = res_m
        self.n = int(size_m / res_m)   # Zellen pro Achse
        self.origin = -size_m / 2.0    # Welt-Koordinate der linken unteren Ecke
        self.logodds = np.zeros((self.n, self.n), dtype=np.float32)

    def world_to_cell(self, x: float, y: float) -> tuple[int, int]:
        return int((x - self.origin) / self.res), int((y - self.origin) / self.res)

    def cell_to_world(self, cx: int, cy: int) -> tuple[float, float]:
        return (self.origin + (cx + 0.5) * self.res,
                self.origin + (cy + 0.5) * self.res)

    def in_bounds(self, cx: int, cy: int) -> bool:
        return 0 <= cx < self.n and 0 <= cy < self.n

    def _ray_cells(self, x0: float, y0: float, x1: float, y1: float) -> list[tuple[int, int]]:
        """Zellen entlang des Strahls (Bresenham), Endzelle exklusiv."""
        x, y = self.world_to_cell(x0, y0)
        x1i, y1i = self.world_to_cell(x1, y1)
        cells: list[tuple[int, int]] = []
        dx, dy = abs(x1i - x), abs(y1i - y)
        sx = 1 if x1i > x else -1
        sy = 1 if y1i > y else -1
        err = dx - dy
        while (x, y) != (x1i, y1i):
            cells.append((x, y))
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                x += sx
            if e2 < dx:
                err += dx
                y += sy
        return cells

    def update(self, pose, scan) -> None:
        """Strahl vom Roboter zu jedem gültigen Messpunkt eintragen."""
        rx, ry = pose.x, pose.y
        for a, r in zip(scan.angles_deg, scan.ranges_mm):
            if r > MAX_RAY_M * 1000:
                continue
            ang = math.radians(a) + pose.theta
            dist = r / 1000.0
            ex, ey = rx + dist * math.cos(ang), ry + dist * math.sin(ang)
            for cx, cy in self._ray_cells(rx, ry, ex, ey):
                if self.in_bounds(cx, cy):
                    self.logodds[cy, cx] = max(L_MIN, self.logodds[cy, cx] + L_FREE)
            cx, cy = self.world_to_cell(ex, ey)
            if self.in_bounds(cx, cy):
                self.logodds[cy, cx] = min(L_MAX, self.logodds[cy, cx] + L_OCC)

    def probability(self) -> np.ndarray:
        return 1.0 - 1.0 / (1.0 + np.exp(self.logodds.astype(np.float64)))

    def occupied_points(self, thresh: float = 0.6, max_points: int = 4000) -> np.ndarray:
        """Welt-Koordinaten belegter Zellen (für ICP), ggf. subsampled."""
        cys, cxs = np.nonzero(self.probability() > thresh)
        if len(cxs) == 0:
            return np.empty((0, 2))
        pts = np.stack([self.origin + (cxs + 0.5) * self.res,
                        self.origin + (cys + 0.5) * self.res], axis=1)
        if len(pts) > max_points:
            idx = np.random.choice(len(pts), max_points, replace=False)
            pts = pts[idx]
        return pts
