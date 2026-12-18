"""EnergyChecker (SYS-MP-004, SYS-MP-008): predict mission energy and enforce the reserve.

Energy = VTOL take-off/landing allowance
       + cruise power x flight time
       + turn penalty x total heading change.

Flight time uses the forecast wind (rev C, CP-003). For each leg the aircraft
crabs into the wind to hold its track, so its ground speed along a track with
unit direction u is

    g = w.u + sqrt(V^2 - |w x u|^2)

where V is airspeed and w the wind vector. A headwind leg is slow and a tailwind
leg is fast. Over a closed route the headwind legs cost more than the tailwind
legs save, so wind always increases energy use.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from .coverage import heading_change
from .scenario import Aircraft


def ground_speed(a: tuple[float, float], b: tuple[float, float], airspeed: float,
                 wind: tuple[float, float] = (0.0, 0.0)) -> float:
    """Ground speed along a->b when crabbing to hold the track (m/s)."""
    d = math.dist(a, b)
    if d == 0:
        return airspeed
    ux, uy = (b[0] - a[0]) / d, (b[1] - a[1]) / d
    along = wind[0] * ux + wind[1] * uy
    cross = wind[0] * uy - wind[1] * ux
    if abs(cross) >= airspeed:
        raise ValueError("crosswind exceeds airspeed: leg is not flyable")
    g = along + math.sqrt(airspeed**2 - cross**2)
    if g <= 0:
        raise ValueError("headwind exceeds airspeed: leg is not flyable")
    return g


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


def leg_times(points: list[tuple[float, float]], ac: Aircraft,
              wind: tuple[float, float] = (0.0, 0.0)) -> list[float]:
    return [math.dist(points[i], points[i + 1]) / ground_speed(points[i], points[i + 1], ac.cruise_speed_mps, wind)
            for i in range(len(points) - 1)]


def estimate(points: list[tuple[float, float]], ac: Aircraft,
             wind: tuple[float, float] = (0.0, 0.0)) -> EnergyEstimate:
    dist = route_length(points)
    t = sum(leg_times(points, ac, wind))
    e = ac.vtol_energy_wh + ac.cruise_power_w * t / 3600.0 + ac.turn_energy_wh_per_rad * heading_change(points)
    return EnergyEstimate(dist, t, e, e / ac.usable_energy_wh)
