"""RouteDeconflictor (SYS-MP-003): shortest paths that stay clear of buffered no-fly zones.

Classic visibility-graph planner. Nodes are the start, the goal and the
vertices of each obstacle inflated by a small extra margin. An edge is allowed
if it does not intersect any obstacle at the *required* buffer. Inflating the
node polygons slightly more than the check polygons means edges that run along
an obstacle never graze it numerically. Dijkstra then finds the shortest path.
"""
from __future__ import annotations

import heapq
import math

from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union
from shapely.prepared import prep

NODE_MARGIN_M = 5.0
# Shapely approximates round buffer corners with chords, which cut up to
# r*(1 - cos(pi/16)) ~ 3.9 m inside a 200 m arc at quad_segs=4. Inflate the
# keep-out by this margin so the *true* clearance is never below buffer_m.
CHORD_MARGIN_M = 5.0


class Deconflictor:
    def __init__(self, no_fly_zones: list[Polygon], buffer_m: float):
        self.buffer_m = buffer_m
        keepout = (
            unary_union([z.buffer(buffer_m + CHORD_MARGIN_M, quad_segs=4) for z in no_fly_zones])
            if no_fly_zones else None
        )
        self.keepout = keepout
        self._prep = prep(keepout) if keepout is not None else None
        self._nodes: list[tuple[float, float]] = []
        if keepout is not None:
            node_poly = keepout.buffer(NODE_MARGIN_M, quad_segs=2)
            geoms = getattr(node_poly, "geoms", [node_poly])
            for g in geoms:
                self._nodes.extend(list(g.exterior.coords)[:-1])
        self._edge_cache: dict[tuple[int, int], float | None] = {}

    # -------------------------------------------------------------- queries
    def clear(self, a: tuple[float, float], b: tuple[float, float]) -> bool:
        if self._prep is None:
            return True
        return not self._prep.intersects(LineString([a, b]))

    def point_clear(self, p: tuple[float, float]) -> bool:
        return self._prep is None or not self._prep.intersects(Point(p))

    def path(self, a: tuple[float, float], b: tuple[float, float]) -> list[tuple[float, float]]:
        """Shortest clear polyline from a to b (inclusive). Raises if none exists."""
        if self.clear(a, b):
            return [a, b]
        nodes = [a, b] + self._nodes
        n = len(nodes)

        def edge(i: int, j: int) -> float | None:
            key = (min(i, j), max(i, j))
            # cache only obstacle-vertex pairs; a/b change every call
            if i >= 2 and j >= 2 and key in self._edge_cache:
                return self._edge_cache[key]
            d = math.dist(nodes[i], nodes[j]) if self.clear(nodes[i], nodes[j]) else None
            if i >= 2 and j >= 2:
                self._edge_cache[key] = d
            return d

        dist = [math.inf] * n
        prev = [-1] * n
        dist[0] = 0.0
        pq = [(0.0, 0)]
        while pq:
            d, u = heapq.heappop(pq)
            if u == 1:
                break
            if d > dist[u]:
                continue
            for v in range(n):
                if v == u:
                    continue
                w = edge(u, v)
                if w is None:
                    continue
                nd = d + w
                if nd < dist[v]:
                    dist[v] = nd
                    prev[v] = u
                    heapq.heappush(pq, (nd, v))
        if math.isinf(dist[1]):
            raise RuntimeError(f"no clear path from {a} to {b}")
        out = [1]
        while out[-1] != 0:
            out.append(prev[out[-1]])
        return [nodes[i] for i in reversed(out)]
