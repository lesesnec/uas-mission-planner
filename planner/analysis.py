"""Search-effectiveness analysis: Monte Carlo time-to-detect for a plan set.

The question a rescue coordinator actually asks is not "what % of the area is
covered" but "how likely are we to find the person, and how soon?". This module
answers it by simulation:

1. Draw N person-in-water positions uniformly over the searchable area.
2. Fly every aircraft's plan on a 1 s timeline (wind-aware ground speeds).
   Mark when the sensor is on (SEARCH legs) and within the sweep half-width of each target.
3. Detection is a Poisson process. Each second inside the swath gives a
   ``hazard`` chance of detection, so each target needs a random exposure
   tau ~ Exp(hazard) seconds before it is detected. This is the same detector
   model the autonomy simulator uses.
4. Time-to-detect = launch + first time cumulative exposure (summed over all
   aircraft) reaches tau. Never reaching it is a miss.

Outputs: probability of detection (POD), time-to-detect percentiles and
P(found within the survival window).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from shapely import contains_xy
from shapely.geometry.base import BaseGeometry

from .energy import ground_speed
from .mission import MissionPlanSet, VehiclePlan


@dataclass
class Effectiveness:
    n_targets: int
    pod: float  # probability of detection by end of mission
    p_found_in_window: float  # P(detected within survival window)
    t50_min: float  # median time-to-detect among detected (minutes)
    t90_min: float  # 90th percentile (minutes)
    times_s: np.ndarray  # per-target time-to-detect (inf = missed)


def sample_targets(area: BaseGeometry, n: int, rng: np.random.Generator) -> np.ndarray:
    minx, miny, maxx, maxy = area.bounds
    out = np.empty((0, 2))
    while len(out) < n:
        pts = rng.uniform((minx, miny), (maxx, maxy), size=(2 * n, 2))
        out = np.vstack([out, pts[contains_xy(area, pts[:, 0], pts[:, 1])]])
    return out[:n]


def timeline(plan: VehiclePlan, airspeed: float, wind: tuple[float, float], dt: float = 1.0) -> tuple[np.ndarray, np.ndarray]:
    """Positions every ``dt`` seconds and whether the sensor is searching at that moment."""
    pos, active = [], []
    carry = 0.0
    for leg in plan.legs:
        on = leg.leg_type == "SEARCH"
        for a, b in zip(leg.points[:-1], leg.points[1:]):
            L = math.dist(a, b)
            if L == 0:
                continue
            g = ground_speed(a, b, airspeed, wind)
            s = carry * g
            while s < L:
                f = s / L
                pos.append((a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])))
                active.append(on)
                s += g * dt
            carry = (s - L) / g
    return np.asarray(pos), np.asarray(active)


def effectiveness(ps: MissionPlanSet, n_targets: int = 2000, seed: int = 0, hazard_per_s: float = 0.5,
                  window_s: float = 2 * 3600, dt: float = 1.0, launch_delay_s: float = 0.0) -> Effectiveness:
    scn = ps.scenario
    rng = np.random.default_rng(seed)
    targets = sample_targets(ps.searchable, n_targets, rng)
    tau = rng.exponential(1.0 / hazard_per_s, size=n_targets)  # required exposure seconds
    half = scn.sweep_width_m / 2

    lines = [timeline(p, scn.aircraft.cruise_speed_mps, scn.wind, dt) for p in ps.plans]
    T = max(len(p) for p, _ in lines)
    times = np.full(n_targets, np.inf)
    chunk = max(1, 4_000_000 // max(T, 1))
    for c0 in range(0, n_targets, chunk):
        tg = targets[c0:c0 + chunk]
        exposure = np.zeros((len(tg), T), dtype=np.float32)
        for pos, active in lines:
            if len(pos) == 0:
                continue
            d2 = (tg[:, None, 0] - pos[None, :, 0]) ** 2 + (tg[:, None, 1] - pos[None, :, 1]) ** 2
            exposure[:, : len(pos)] += ((d2 <= half * half) & active[None, :]).astype(np.float32) * dt
        cum = np.cumsum(exposure, axis=1)
        hit = cum >= tau[c0:c0 + chunk, None]
        found = hit.any(axis=1)
        first = hit.argmax(axis=1)
        times[c0:c0 + chunk] = np.where(found, launch_delay_s + first * dt, np.inf)

    det = times[np.isfinite(times)]
    return Effectiveness(
        n_targets=n_targets,
        pod=float(np.isfinite(times).mean()),
        p_found_in_window=float((times <= window_s).mean()),
        t50_min=float(np.percentile(det, 50) / 60) if len(det) else math.inf,
        t90_min=float(np.percentile(det, 90) / 60) if len(det) else math.inf,
        times_s=times,
    )
