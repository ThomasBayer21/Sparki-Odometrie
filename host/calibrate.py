#!/usr/bin/env python3
"""Kalibrierung ausmessen: mm pro Schritt und Spurweite (Track Width).

Vorgehen (siehe README): definierte Strecken fahren lassen, Ist-Werte messen,
daraus die Konstanten rechnen und in calibration.json speichern.

  python3 calibrate.py --bt AA:BB:CC:DD:EE:FF     # echter Sparki
  python3 calibrate.py --sim                      # Demo am Simulator
"""
from __future__ import annotations

import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from sparkimap.link import BTSocketTransport, Link, SerialTransport
from sparkimap.odometry import STEPS_PER_REV, Calibration
from sparkimap.sim import open_sim

HERE = os.path.dirname(os.path.abspath(__file__))


def connect(args) -> Link:
    if args.sim:
        t, _ = open_sim()
        return Link(t)
    if args.bt:
        return Link(BTSocketTransport(args.bt, timeout=0.2))
    return Link(SerialTransport(args.port, args.baud, timeout=0.2))


def main() -> None:
    p = argparse.ArgumentParser()
    p.add_argument("--port", default="/dev/rfcomm0")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--bt", default=None, help="BT-MAC des Sparki")
    p.add_argument("--sim", action="store_true", help="virtueller Sparki")
    p.add_argument("--out", default=os.path.join(HERE, "calibration.json"))
    args = p.parse_args()

    link = connect(args)
    print("ping:", link.ping(), "ms")
    cal = Calibration()

    # 1) mm pro Schritt: 1 m geradeaus (nominal), Ist-Strecke messen
    steps = int(round(1000.0 / cal.mm_per_step))
    input(f"[1] Sparki fährt {steps} Schritte geradeaus (nominal 1000 mm). "
          "Strecke auf dem Boden markieren, Enter drücken ...")
    link.move(steps, steps, speed_pct=30)
    measured_mm = float(input("    Tatsächlich gefahrene Strecke in mm: "))
    cal.mm_per_step = measured_mm / steps
    print(f"    -> mm_per_step = {cal.mm_per_step:.5f}")

    # 2) Spurweite: 360° Drehung auf der Stelle, Ist-Winkel messen
    steps_per_deg = (cal.track_width_mm / 50.0) * STEPS_PER_REV / 360.0
    rot = int(round(360.0 * steps_per_deg))
    input(f"[2] Sparki dreht {rot} Schritte pro Rad auf der Stelle (nominal 360°). "
          "Enter drücken ...")
    link.move(-rot, rot, speed_pct=30)
    measured_deg = float(input("    Tatsächlich gedrehter Winkel in Grad: "))
    cal.track_width_mm = 2.0 * rot * cal.mm_per_step / math.radians(measured_deg)
    print(f"    -> track_width_mm = {cal.track_width_mm:.2f}")

    cal.save(args.out)
    print(f"Gespeichert: {args.out}  ({cal})")
    link.close()


if __name__ == "__main__":
    main()
