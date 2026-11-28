"""Point-to-Point ICP in 2D (geschlossene Form per SVD) — NumPy-only.

Korrigiert die Odometrie-Pose, indem ein aktueller Scan gegen die bereits
kartierten Punkte (belegte Zellen der Occupancy-Grid) matcht wird.
"""
from __future__ import annotations

import math

import numpy as np


def best_transform(src: np.ndarray, dst: np.ndarray) -> tuple[float, float, float]:
    """2D-starr-Transform (dx, dy, dtheta), das src least-squares auf dst abbildet."""
    mu_s = src.mean(axis=0)
    mu_d = dst.mean(axis=0)
    src_c = src - mu_s
    dst_c = dst - mu_d
    U, _, Vt = np.linalg.svd(src_c.T @ dst_c)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:  # Reflexion verhindern
        Vt[-1, :] *= -1
        R = Vt.T @ U.T
    dtheta = math.atan2(R[1, 0], R[0, 0])
    t = mu_d - R @ mu_s
    return float(t[0]), float(t[1]), float(dtheta)


def icp(map_points: np.ndarray, scan_world: np.ndarray,
        max_iter: int = 12, max_corr: float = 0.6, tol: float = 1e-4):
    """Matcht scan_world (Scan in Welt-KS bei aktueller Pose-Schätzung) gegen map_points.

    Rückgabe: (dx, dy, dtheta, fitness, ok) — die Korrektur ist auf die Pose zu addieren.
    fitness = mittlerer Abstand der nächsten Nachbarn nach dem Match (m).
    """
    if len(map_points) < 10 or len(scan_world) < 5:
        return 0.0, 0.0, 0.0, float("inf"), False
    src0 = scan_world.copy()
    pts = src0.copy()
    for _ in range(max_iter):
        d = np.sqrt(((pts[:, None, :] - map_points[None, :, :]) ** 2).sum(-1))
        nn = d.argmin(axis=1)
        dist = d[np.arange(len(pts)), nn]
        keep = dist < max_corr
        if keep.sum() < 5:
            break
        dx, dy, dth = best_transform(pts[keep], map_points[nn][keep])
        c, s = math.cos(dth), math.sin(dth)
        pts = pts @ np.array([[c, -s], [s, c]]).T + np.array([dx, dy])
        if abs(dx) + abs(dy) + abs(dth) < tol:
            break
    d = np.sqrt(((pts[:, None, :] - map_points[None, :, :]) ** 2).sum(-1))
    fitness = float(d.min(axis=1).mean())
    # Gesamt-Korrektur geschlossen aus Anfangs- und Endpunkten (exakte Komposition)
    dx, dy, dth = best_transform(src0, pts)
    return dx, dy, dth, fitness, True
