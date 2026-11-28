"""Differential-Drive-Odometrie aus Schrittzahlen — ohne Encoder.

Sparki hat zwei Schrittmotoren: Aus den Schrittimpulsen folgt die Strecke exakt
(open loop). Systematische Fehler (Radabstand, mm/Schritt) werden in
calibrate.py ausgemessen und landen in calibration.json.
"""
from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass

# Nominelle Sparki-Werte aus SparkiLib: STEPS_PER_REV=4096, Raddurchmesser 5.0 cm, Spurweite 8.51 cm
STEPS_PER_REV = 4096
WHEEL_DIAMETER_MM = 50.0
TRACK_WIDTH_MM_NOMINAL = 85.1
MM_PER_STEP_NOMINAL = math.pi * WHEEL_DIAMETER_MM / STEPS_PER_REV  # ~0.03835 mm


@dataclass
class Calibration:
    mm_per_step: float = MM_PER_STEP_NOMINAL
    track_width_mm: float = TRACK_WIDTH_MM_NOMINAL

    @classmethod
    def load(cls, path: str) -> "Calibration":
        with open(path, "r", encoding="utf-8") as f:
            d = json.load(f)
        return cls(mm_per_step=float(d["mm_per_step"]), track_width_mm=float(d["track_width_mm"]))

    def save(self, path: str) -> None:
        with open(path, "w", encoding="utf-8") as f:
            json.dump(asdict(self), f, indent=2)


def wrap_angle(a: float) -> float:
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def steps_to_delta(left_steps: int, right_steps: int, cal: Calibration) -> tuple[float, float]:
    """(ds [m], dtheta [rad]) aus den Schritten beider Räder (Differential-Drive-Modell)."""
    ds = (left_steps + right_steps) / 2.0 * cal.mm_per_step / 1000.0
    dtheta = (right_steps - left_steps) * cal.mm_per_step / cal.track_width_mm
    return ds, dtheta


@dataclass
class Pose:
    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0

    def integrate(self, ds: float, dtheta: float) -> None:
        """Midpoint-Integration — genauer als Euler, besonders bei Drehungen."""
        th_mid = self.theta + dtheta / 2.0
        self.x += ds * math.cos(th_mid)
        self.y += ds * math.sin(th_mid)
        self.theta = wrap_angle(self.theta + dtheta)

    def transform(self, lx: float, ly: float) -> tuple[float, float]:
        """Punkt aus dem Roboter-KS (x vorwärts, y links) ins Welt-KS."""
        c, s = math.cos(self.theta), math.sin(self.theta)
        return self.x + c * lx - s * ly, self.y + s * lx + c * ly
