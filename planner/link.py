"""LinkRangeChecker (SYS-MP-005): flag out-of-range legs and place the lost-link rally point."""
from __future__ import annotations

import math

from shapely.geometry import Point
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


def split_at_range(points: list[XY], gcs: XY, link_range_m: float) -> list[XY]:
    """Insert a waypoint wherever a leg crosses the link-range circle.

    Without this, a 7 km search track that is only out of range for its last
    1.5 km would count as fully silent, and the declared windows would be several
    times longer than the real silence. Inserted points sit 1 cm inside the
    circle, so every leg is either fully in range or fully out of it.
    """
    out = [points[0]]
    R = link_range_m
    for a, b in zip(points[:-1], points[1:]):
        ax, ay = a[0] - gcs[0], a[1] - gcs[1]
        dx, dy = b[0] - a[0], b[1] - a[1]
        A = dx * dx + dy * dy
        B = 2 * (ax * dx + ay * dy)
        C = ax * ax + ay * ay - R * R
        disc = B * B - 4 * A * C
        if A > 0 and disc > 0:
            r = math.sqrt(disc)
            for t in sorted({(-B - r) / (2 * A), (-B + r) / (2 * A)}):
                if 1e-6 < t < 1 - 1e-6:
                    x, y = ax + t * dx, ay + t * dy
                    k = (R - 0.01) / math.hypot(x, y)
                    out.append((gcs[0] + x * k, gcs[1] + y * k))
        out.append(b)
    return out


def link_loss_windows(points: list[XY], times: list[float], gcs: XY, link_range_m: float) -> list[dict]:
    """Group consecutive out-of-range legs into planned link-loss windows (SYS-MP-005, rev C).

    Leg i runs from waypoint i to waypoint i+1, so a run of legs i..j is declared
    as waypoints i..j+1 with the summed predicted flight time.
    """
    legs = out_of_range_legs(points, gcs, link_range_m)
    windows: list[dict] = []
    for i in legs:
        if windows and windows[-1]["_last"] == i - 1:
            w = windows[-1]
            w["_last"] = i
            w["toSeq"] = i + 1
            w["predictedDuration_s"] += times[i]
        else:
            windows.append({"fromSeq": i, "toSeq": i + 1, "predictedDuration_s": times[i], "_last": i})
    for w in windows:
        del w["_last"]
        w["predictedDuration_s"] = round(w["predictedDuration_s"], 1)
    return windows


def rally_point(region: BaseGeometry, gcs: XY, max_range_m: float, deconflictor: Deconflictor,
                ring_step_m: float = 250.0, max_rings: int = 80, hold_clearance_m: float = 300.0) -> XY:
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
        # Clear of the buffered zone by a holding orbit (200 m) plus wind drift margin, so an
        # aircraft loitering at the rally point never has to rely on the geofence (finding F-5).
        if math.dist(p, gcs) > max_range_m + 1e-6:
            return False
        if deconflictor.keepout is None:
            return True
        return Point(p).distance(deconflictor.keepout) >= hold_clearance_m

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
