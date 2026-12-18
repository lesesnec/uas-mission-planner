"""AreaPartitioner (SYS-MP-002): split the searchable area into equal-area strips.

The area is rotated so its long axis lies along x, then cut with lines of
constant x. Each cut position is found by bisection so the strip to its left
holds exactly k/N of the total area. Strips are contiguous and deterministic,
and each one is roughly as wide as the area itself, which keeps the number of
track turns low (see trade study TS-4 in sar-uas-mbse).
"""
from __future__ import annotations

import math

from shapely import affinity
from shapely.geometry import MultiPolygon, Polygon, box
from shapely.geometry.base import BaseGeometry


def long_axis_angle(poly: BaseGeometry) -> float:
    """Angle (rad) of the long side of the minimum rotated bounding rectangle."""
    rect = poly.minimum_rotated_rectangle
    xs, ys = rect.exterior.coords.xy
    edges = [(xs[i + 1] - xs[i], ys[i + 1] - ys[i]) for i in range(2)]
    dx, dy = max(edges, key=lambda e: math.hypot(*e))
    return math.atan2(dy, dx)


def _left_of(poly: BaseGeometry, x: float) -> BaseGeometry:
    minx, miny, maxx, maxy = poly.bounds
    return poly.intersection(box(minx - 1, miny - 1, x, maxy + 1))


def partition(area: BaseGeometry, n: int, tol_m2: float = 1.0) -> list[BaseGeometry]:
    """Split ``area`` into ``n`` pieces of equal area. Returns pieces in the original frame."""
    if n < 1:
        raise ValueError("need at least one aircraft")
    if n == 1:
        return [area]
    theta = long_axis_angle(area)
    origin = area.centroid
    rot = affinity.rotate(area, -theta, origin=origin, use_radians=True)
    minx, _, maxx, _ = rot.bounds
    total = rot.area

    cuts = [minx]
    for k in range(1, n):
        target = total * k / n
        lo, hi = cuts[-1], maxx
        while hi - lo > 0.01:
            mid = 0.5 * (lo + hi)
            if _left_of(rot, mid).area < target:
                lo = mid
            else:
                hi = mid
            if abs(_left_of(rot, mid).area - target) < tol_m2:
                break
        cuts.append(0.5 * (lo + hi))
    cuts.append(maxx + 1)

    pieces = []
    _, miny, _, maxy = rot.bounds
    for a, b in zip(cuts[:-1], cuts[1:]):
        strip = rot.intersection(box(a, miny - 1, b, maxy + 1))
        pieces.append(affinity.rotate(strip, theta, origin=origin, use_radians=True))
    return pieces


def balance(pieces: list[BaseGeometry]) -> float:
    """Largest relative deviation of any piece's area from the mean (SYS-MP-002 metric)."""
    areas = [p.area for p in pieces]
    mean = sum(areas) / len(areas)
    return max(abs(a - mean) / mean for a in areas)


def as_polygons(geom: BaseGeometry) -> list[Polygon]:
    if isinstance(geom, Polygon):
        return [geom] if not geom.is_empty else []
    if isinstance(geom, MultiPolygon):
        return list(geom.geoms)
    return [g for g in getattr(geom, "geoms", []) if isinstance(g, Polygon)]
