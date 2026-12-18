"""LinkRangeChecker (SYS-MP-005): flag out-of-range legs and place the lost-link rally point."""
from __future__ import annotations

import math

from shapely.geometry.base import BaseGeometry

from .deconflict import Deconflictor

XY = tuple[float, float]


def out_of_range_legs(points: list[XY], gcs: XY, link_range_m: float) -> list[int]:
    """Indices i of legs (points[i] -> points[i+1]) that leave link range.

    Distance from a fixed point is convex along a straight segment, so a leg is
    in range if and only if both of its endpoints are.
    """
    def far(p: XY) -> bool:
        return math.dist(p, gcs) > link_range_m

    return [i for i in range(len(points) - 1) if far(points[i]) or far(points[i + 1])]


def rally_point(region: BaseGeometry, gcs: XY, max_range_m: float, deconflictor: Deconflictor,
                ring_step_m: float = 250.0, max_rings: int = 80) -> XY:
    """Point closest to the aircraft's sub-area centroid that is in range and clear of all NFZs.

    Start at the centroid, pulled back along the line to the GCS until it is within
    ``max_range_m``. If that point is inside a buffered NFZ, search outward on
    concentric rings for the nearest clear point that is still in range.
    """
    c = region.centroid
    dx, dy = c.x - gcs[0], c.y - gcs[1]
    d = math.hypot(dx, dy)
    scale = min(1.0, max_range_m / d) if d > 0 else 1.0
    target = (gcs[0] + dx * scale, gcs[1] + dy * scale)

    def ok(p: XY) -> bool:
        return math.dist(p, gcs) <= max_range_m + 1e-6 and deconflictor.point_clear(p)

    if ok(target):
        return target
    for k in range(1, max_rings + 1):
        r = k * ring_step_m
        cands = [(target[0] + r * math.cos(a), target[1] + r * math.sin(a))
                 for a in [2 * math.pi * i / 32 for i in range(32)]]
        cands = [p for p in cands if ok(p)]
        if cands:
            return min(cands, key=lambda p: math.dist(p, (c.x, c.y)))
    raise RuntimeError("no valid rally point found")
