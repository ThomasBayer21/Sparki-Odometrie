#!/usr/bin/env python3
"""Tests für die Host-Pipeline — laufen komplett ohne Hardware (inkl. Sim-End-to-End).

  python3 tests/test_pipeline.py
"""
import math
import os
import struct
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from sparkimap.grid import OccupancyGrid
from sparkimap.icp import best_transform, icp
from sparkimap.link import Link
from sparkimap.odometry import Calibration, Pose, steps_to_delta
from sparkimap.protocol import FrameDecoder, crc8, encode
from sparkimap.scan import Scan
from sparkimap.sim import open_sim
from sparkimap.slam import Slam


def test_protocol():
    payload = struct.pack("<iiB", -123456, 567890, 42)
    raw = encode(0x02, 7, payload)
    frames = FrameDecoder().feed(raw)
    assert len(frames) == 1 and frames[0].type == 0x02 and frames[0].seq == 7
    assert frames[0].payload == payload
    # kaputtes Frame (CRC falsch) wird verworfen, folgendes heil
    bad = bytearray(raw)
    bad[-1] ^= 0xFF
    frames = FrameDecoder().feed(bytes(bad) + encode(0x81, 1, b"\x01\x00\x00\x00"))
    assert len(frames) == 1 and frames[0].type == 0x81
    # crc8 Referenzwert (CRC-8/SMBUS von "123456789" = 0xF4)
    assert crc8(b"123456789") == 0xF4
    print("PASS protocol")


def test_odometry():
    cal = Calibration()
    p = Pose()
    s_1m = 1000.0 / cal.mm_per_step          # exakte (Fließkomma-)Schrittzahl
    s_90 = (math.pi / 2) * cal.track_width_mm / (2 * cal.mm_per_step)
    for _ in range(4):  # Quadrat fahren -> wieder am Start
        ds, dth = steps_to_delta(s_1m, s_1m, cal)
        p.integrate(ds, dth)
        ds, dth = steps_to_delta(-s_90, s_90, cal)
        p.integrate(ds, dth)
    assert abs(p.x) < 1e-9 and abs(p.y) < 1e-9 and abs(p.theta) < 1e-12, (p.x, p.y, p.theta)
    print("PASS odometry (Quadrat schließt exakt)")


def test_grid():
    g = OccupancyGrid(size_m=10.0, res_m=0.05)
    pose = Pose(0.0, 0.0, 0.0)
    scan = Scan([0.0], [2000])  # eine Wand 2 m vor dem Roboter
    g.update(pose, scan)
    cx, cy = g.world_to_cell(2.0, 0.0)
    assert g.logodds[cy, cx] > 0.8, "Endzelle muss belegt sein"
    fx, fy = g.world_to_cell(1.0, 0.0)
    assert g.logodds[fy, fx] < -0.8, "Zelle auf dem Strahl muss frei sein"
    for _ in range(5):  # wiederholte Messung -> Log-Odds akkumulieren über 3
        g.update(pose, scan)
    assert g.logodds[cy, cx] > 3.0
    pts = g.occupied_points()
    assert len(pts) >= 1
    print(f"PASS grid (belegte Punkte: {len(pts)})")


def test_icp():
    rng = np.random.default_rng(42)
    map_pts = rng.uniform(-2, 2, size=(300, 2))
    dx, dy, dth = 0.15, -0.1, math.radians(6)
    c, s = math.cos(dth), math.sin(dth)
    moved = map_pts @ np.array([[c, -s], [s, c]]).T + np.array([dx, dy])
    ex, ey, eth, fitness, ok = icp(map_pts, moved)
    # erwartet: Korrektur, die `moved` wieder auf map_pts abbildet (Inverse der Bewegung)
    bx, by, bth = best_transform(moved, map_pts)
    assert ok and fitness < 1e-6
    assert abs(ex - bx) < 1e-6 and abs(ey - by) < 1e-6 and abs(eth - bth) < 1e-6
    assert abs(eth + dth) < 1e-6  # Winkelsinn: -6 deg
    print("PASS icp (bekannte Transformation wird rekonstruiert)")


def test_end_to_end_sim():
    import random
    random.seed(42)  # deterministisch
    t, robot = open_sim()
    link = Link(t, on_log=lambda m: None)
    assert link.ping() is not None
    cal = Calibration()
    slam = Slam(cal)
    s_a = int(round(1500.0 / cal.mm_per_step))
    s_b = int(round(600.0 / cal.mm_per_step))
    s_90 = int(round((math.pi / 2) * cal.track_width_mm / (2 * cal.mm_per_step)))
    for _ in range(2):  # Rechteck 1.5 x 0.6 m (rechts abbiegen), 2 Runden
        for mm in (s_a, s_b):
            r = link.move(mm, mm)
            slam.apply_move(*r)
            slam.apply_scan(link.scan(-75, 75, 5, 3))
            r = link.move(s_90, -s_90)
            slam.apply_move(*r)
            slam.apply_scan(link.scan(-75, 75, 5, 3))
    from sparkimap.odometry import wrap_angle
    err = math.hypot(slam.pose.x - robot.x, slam.pose.y - robot.y)
    th_err = abs(wrap_angle(slam.pose.theta - robot.th))
    n_occ = len(slam.grid.occupied_points())
    print(f"  E2E: pose err = {err * 100:.1f} cm, theta err = {math.degrees(th_err):.2f} deg, "
          f"loop_closures={slam.loop_closures}, belegte Zellen={n_occ}")
    assert err < 0.15, f"Pose-Fehler zu groß: {err:.3f} m"
    assert math.degrees(th_err) < 8.0, f"Winkel-Fehler zu groß: {math.degrees(th_err):.2f} deg"
    assert n_occ > 50, "Karte hat zu wenig belegte Zellen"
    link.close()
    print("PASS end-to-end (Sim: Rechteck 2 Runden, SLAM-Tracking gegen Ground Truth)")


if __name__ == "__main__":
    test_protocol()
    test_odometry()
    test_grid()
    test_icp()
    test_end_to_end_sim()
    print("\nAlle Tests bestanden.")
