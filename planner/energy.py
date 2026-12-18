"""EnergyChecker (SYS-MP-004): predict mission energy and enforce the reserve.

Energy = VTOL take-off/landing allowance
       + cruise power x flight time
       + turn penalty x total heading change.
Still air. Wind is a known gap (risk R-3), which the in-flight EnergyMonitor
covers (SYS-MA-005).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from .coverage import heading_change
from .scenario import Aircraft


@dataclass
class EnergyEstimate:
    distance_m: float
    duration_s: float
    energy_wh: float
    fraction: float  # of usable energy

    def within_reserve(self, reserve_fraction: float) -> bool:
        return self.fraction <= 1.0 - reserve_fraction + 1e-9


def route_length(points: list[tuple[float, float]]) -> float:
    return sum(math.dist(points[i], points[i + 1]) for i in range(len(points) - 1))


def estimate(points: list[tuple[float, float]], ac: Aircraft) -> EnergyEstimate:
    dist = route_length(points)
    t = dist / ac.cruise_speed_mps
    e = ac.vtol_energy_wh + ac.cruise_power_w * t / 3600.0 + ac.turn_energy_wh_per_rad * heading_change(points)
    return EnergyEstimate(dist, t, e, e / ac.usable_energy_wh)
