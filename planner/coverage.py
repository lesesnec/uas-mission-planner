"""CoveragePlanner (SYS-MP-001): parallel-track (boustrophedon) search pattern.

Tracks run along each sub-area's long axis, spaced ``track_spacing`` apart and
starting half a spacing in from the edge. Each track is clipped to the flyable
region (sub-area minus buffered no-fly zones), so one track can split into
several segments around a zone. Segments are flown in lawnmower order, and the
gaps between them are bridged by the deconflictor.
"""
from __future__ import annotations

import math

import numpy as np
from shapely import affinity
from shapely.geometry import LineString, MultiLineString
from shapely.geometry.base import BaseGeometry
from shapely.ops import unary_union

from .partition import long_axis_angle

XY = tuple[float, float]
MIN_SEGMENT_M = 1.0


def lanes(region: BaseGeometry, flyable: BaseGeometry, spacing: float,
          theta: float | None = None) -> list[list[tuple[XY, XY]]]:
    """Return tracks as lists of (start, end) segments, running at angle ``theta`` (rad).

    Default orientation is the region's long axis (fewest turns).
    """
    if theta is None:
        theta = long_axis_angle(region)
    origin = region.centroid
    rot_region = affinity.rotate(region, -theta, origin=origin, use_radians=True)
    rot_fly = affinity.rotate(flyable, -theta, origin=origin, use_radians=True)
    minx, miny, maxx, maxy = rot_region.bounds

    out: list[list[tuple[XY, XY]]] = []
    for y in np.arange(miny + spacing / 2, maxy, spacing):
        line = LineString([(minx - 10, y), (maxx + 10, y)])
        cut = line.intersection(rot_fly)
        parts = cut.geoms if isinstance(cut, MultiLineString) else [cut]
        segs = []
        for p in parts:
            if p.is_empty or p.geom_type != "LineString" or p.length < MIN_SEGMENT_M:
                continue
            (x0, _), (x1, _) = p.coords[0], p.coords[-1]
            a, b = sorted([x0, x1])
            segs.append((a, b))
        segs.sort()
        if segs:
            back = []
            for a, b in segs:
                seg = LineString([(a, y), (b, y)])
                seg = affinity.rotate(seg, theta, origin=origin, use_radians=True)
                back.append((tuple(seg.coords[0]), tuple(seg.coords[-1])))
            out.append(back)
    return out


def boustrophedon(track_list: list[list[tuple[XY, XY]]], reverse_order: bool, flip_first: bool) -> list[XY]:
    """Flatten tracks into an ordered list of search points, alternating direction."""
    order = list(reversed(track_list)) if reverse_order else list(track_list)
    pts: list[XY] = []
    forward = not flip_first
    for segs in order:
        seq = segs if forward else [(b, a) for a, b in reversed(segs)]
        for a, b in seq:
            pts.extend([a, b])
        forward = not forward
    return pts


def coverage_fraction(search_legs: list[list[XY]], searchable: BaseGeometry, sweep_width: float) -> float:
    """Fraction of ``searchable`` inside the union of sensor swaths along search legs."""
    if searchable.area == 0:
        return 1.0
    lines = [LineString(leg) for leg in search_legs if len(leg) >= 2 and LineString(leg).length > 0]
    if not lines:
        return 0.0
    swath = unary_union(lines).buffer(sweep_width / 2, cap_style="flat", quad_segs=4)
    return swath.intersection(searchable).area / searchable.area


def heading_change(points: list[XY]) -> float:
    """Total absolute heading change (rad) along a polyline."""
    total = 0.0
    for i in range(1, len(points) - 1):
        a = math.atan2(points[i][1] - points[i - 1][1], points[i][0] - points[i - 1][0])
        b = math.atan2(points[i + 1][1] - points[i][1], points[i + 1][0] - points[i][0])
        d = (b - a + math.pi) % (2 * math.pi) - math.pi
        total += abs(d)
    return total
