"""SLAM-Pipeline: Odometrie vorhersagen -> ICP gegen Karte korrigieren -> Grid updaten -> Loop Closure."""
from __future__ import annotations

import math

import numpy as np

from .grid import OccupancyGrid
from .icp import icp
from .odometry import Calibration, Pose, steps_to_delta, wrap_angle
from .scan import Scan


class Slam:
    def __init__(self, cal: Calibration, grid: OccupancyGrid | None = None,
                 map_radius_m: float = 4.0):
        self.cal = cal
        self.grid = grid or OccupancyGrid()
        self.pose = Pose()
        self.poses: list[Pose] = [Pose()]   # Pose nach jedem Move (Index 0 = Start)
        self.scans: list[Scan] = []         # Scan i wurde bei poses[i+1] aufgenommen
        self.map_radius_m = map_radius_m
        self.loop_closures = 0

    # --- Odometrie ---
    def apply_move(self, left_steps: int, right_steps: int) -> tuple[float, float]:
        ds, dth = steps_to_delta(left_steps, right_steps, self.cal)
        self.pose.integrate(ds, dth)
        self.poses.append(Pose(self.pose.x, self.pose.y, self.pose.theta))
        return ds, dth

    # --- Karte ---
    def _map_points_near(self, max_points: int = 3000) -> np.ndarray:
        pts = self.grid.occupied_points(max_points=8000)
        if len(pts) == 0:
            return pts
        d = np.hypot(pts[:, 0] - self.pose.x, pts[:, 1] - self.pose.y)
        near = pts[d < self.map_radius_m]
        if len(near) > max_points:
            near = near[np.random.choice(len(near), max_points, replace=False)]
        return near

    def apply_scan(self, scan: Scan, use_icp: bool = True,
                   max_fitness: float = 0.15, max_corr_m: float = 0.10,
                   max_corr_rad: float = 0.10) -> dict:
        """Scan verarbeiten: ICP-Korrektur (nur kleine, sichere Korrekturen) + Grid-Update.

        Reine Odometrie driftet zwischen zwei Scans nur wenig (langsam fahren!),
        deshalb werden große ICP-Sprünge verworfen — die sind fast immer falsche
        Matches (z. B. in symmetrischen Räumen).
        """
        info = {"fitness": None, "icp": (0.0, 0.0, 0.0), "loop_closure": False}
        if self.scans and use_icp:
            mp = self._map_points_near()
            sw = scan.world_points(self.pose)
            if len(mp) >= 10 and len(sw) >= 5:
                dx, dy, dth, fitness, ok = icp(mp, sw, max_corr=0.6)
                if (ok and fitness < max_fitness
                        and math.hypot(dx, dy) < max_corr_m and abs(dth) < max_corr_rad):
                    self.pose.x += dx
                    self.pose.y += dy
                    self.pose.theta = wrap_angle(self.pose.theta + dth)
                    info["fitness"] = fitness
                    info["icp"] = (dx, dy, dth)
        self.grid.update(self.pose, scan)
        self.scans.append(scan)
        self.poses[-1] = Pose(self.pose.x, self.pose.y, self.pose.theta)
        info["loop_closure"] = self._check_loop_closure(scan)
        self.loop_closures += int(info["loop_closure"])
        return info

    # --- Loop Closure ---
    def _check_loop_closure(self, scan: Scan,
                            min_dist: float = 0.6, min_gap: int = 8,
                            max_fitness: float = 0.05, max_corr_m: float = 0.3) -> bool:
        """Pose nahe an einer früheren Pose? Dann ICP gegen die Karte und Residuen verteilen.

        Strengere Akzeptanz als beim normalen Scan-Matching: Hier darf die Korrektur
        größer sein (das ist der Sinn von Loop Closure), muss aber sehr gut passen.
        """
        n = len(self.poses)
        if n < min_gap + 2:
            return False
        for i in range(n - min_gap - 1):
            p = self.poses[i]
            if math.hypot(p.x - self.pose.x, p.y - self.pose.y) < min_dist:
                mp = self._map_points_near(max_points=4000)
                sw = scan.world_points(self.pose)
                if len(mp) < 10 or len(sw) < 5:
                    return False
                dx, dy, dth, fitness, ok = icp(mp, sw, max_corr=0.6)
                if ok and fitness < max_fitness and math.hypot(dx, dy) < max_corr_m:
                    m = n - i
                    for k in range(i, n):  # Korrektur linear auf die Posen seit dem Match verteilen
                        f = (k - i) / max(m - 1, 1)
                        self.poses[k].x += dx * f
                        self.poses[k].y += dy * f
                        self.poses[k].theta = wrap_angle(self.poses[k].theta + dth * f)
                    self.pose = Pose(self.poses[-1].x, self.poses[-1].y, self.poses[-1].theta)
                    self._rebuild_grid()
                    return True
        return False

    def _rebuild_grid(self) -> None:
        """Grid aus allen Scans mit den korrigierten Posen neu aufbauen."""
        old = self.grid
        self.grid = OccupancyGrid(size_m=old.n * old.res, res_m=old.res)
        for pose, scan in zip(self.poses[1:], self.scans):
            self.grid.update(pose, scan)
