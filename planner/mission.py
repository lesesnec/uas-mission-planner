"""Mission Planning orchestrator: SearchTasking -> one MissionPlan per aircraft.

Pipeline (mirrors the MissionPlanning decomposition in sar-uas-mbse):
    AreaPartitioner -> CoveragePlanner -> RouteDeconflictor -> EnergyChecker
    -> LinkRangeChecker -> PlanExporter
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field

from shapely.geometry.base import BaseGeometry
from shapely.ops import unary_union

from . import coverage, energy, link, partition
from .deconflict import Deconflictor
from .scenario import Scenario

XY = tuple[float, float]
CLIP_MARGIN_M = 2.0


@dataclass
class Leg:
    points: list[XY]
    leg_type: str  # TRANSIT | SEARCH | RETURN


@dataclass
class VehiclePlan:
    vehicle_id: str
    region: BaseGeometry
    legs: list[Leg]
    rally: XY
    estimate: energy.EnergyEstimate
    out_of_link_legs: list[int]
    coverage_fraction: float
    status: str = "ACCEPTED"
    reasons: list[str] = field(default_factory=list)

    @property
    def waypoints(self) -> list[tuple[XY, str]]:
        """Flattened (point, legType) list with consecutive duplicates removed."""
        out: list[tuple[XY, str]] = []
        for leg in self.legs:
            for p in leg.points:
                if out and math.dist(out[-1][0], p) < 1e-6:
                    continue
                out.append((p, leg.leg_type))
        return out

    @property
    def route(self) -> list[XY]:
        return [p for p, _ in self.waypoints]


@dataclass
class MissionPlanSet:
    scenario: Scenario
    plans: list[VehiclePlan]
    searchable: BaseGeometry
    keepout: BaseGeometry | None
    balance: float
    coverage_fraction: float
    planning_time_s: float

    @property
    def accepted(self) -> bool:
        return all(p.status == "ACCEPTED" for p in self.plans)


def _bridge(dec: Deconflictor, pts: list[XY]) -> list[XY]:
    """Insert deconflicted detours between consecutive points where needed."""
    out = [pts[0]]
    for a, b in zip(pts[:-1], pts[1:]):
        out.extend(dec.path(a, b)[1:])
    return out


def plan_vehicle(scn: Scenario, vid: str, region: BaseGeometry, dec: Deconflictor,
                 searchable: BaseGeometry) -> VehiclePlan:
    gcs: XY = (0.0, 0.0)
    # Clip tracks a couple of metres outside the keep-out so track ends are strictly clear
    # (a point exactly on the keep-out boundary would count as intersecting it).
    flyable = region.difference(dec.keepout.buffer(CLIP_MARGIN_M)) if dec.keepout is not None else region
    tracks = coverage.lanes(region, flyable, scn.track_spacing_m)
    if not tracks:
        raise RuntimeError(f"{vid}: region has no flyable track")

    # Pick the lawnmower orientation that minimises transit + return distance.
    best = None
    for rev in (False, True):
        for flip in (False, True):
            pts = coverage.boustrophedon(tracks, rev, flip)
            cost = math.dist(gcs, pts[0]) + math.dist(pts[-1], gcs)
            if best is None or cost < best[0]:
                best = (cost, pts)
    search_pts = _bridge(dec, best[1])

    legs = [
        Leg(dec.path(gcs, search_pts[0]), "TRANSIT"),
        Leg(search_pts, "SEARCH"),
        Leg(dec.path(search_pts[-1], gcs), "RETURN"),
    ]
    route = [p for leg in legs for p in leg.points]
    est = energy.estimate(route, scn.aircraft)
    rally = link.rally_point(region, gcs, scn.rally_range_fraction * scn.link_range_m, dec)

    plan = VehiclePlan(vid, region, legs, rally, est, [], 0.0)
    plan.out_of_link_legs = link.out_of_range_legs(plan.route, gcs, scn.link_range_m)
    region_searchable = region.intersection(searchable)
    plan.coverage_fraction = coverage.coverage_fraction([search_pts], region_searchable, scn.sweep_width_m)

    if not est.within_reserve(scn.energy_reserve_fraction):
        plan.status = "REJECTED"
        plan.reasons.append(
            f"predicted energy {est.fraction:.0%} of usable exceeds {1 - scn.energy_reserve_fraction:.0%} limit (SYS-MP-004)"
        )
    return plan


def plan_mission(scn: Scenario) -> MissionPlanSet:
    t0 = time.perf_counter()
    nfz = scn.no_fly_zones
    searchable = scn.search_area.difference(unary_union(nfz)) if nfz else scn.search_area
    dec = Deconflictor(nfz, scn.nfz_buffer_m)

    pieces = partition.partition(searchable, scn.n_aircraft)
    plans = [plan_vehicle(scn, f"TERN-{i + 1}", piece, dec, searchable) for i, piece in enumerate(pieces)]

    all_search = [leg.points for p in plans for leg in p.legs if leg.leg_type == "SEARCH"]
    cov = coverage.coverage_fraction(all_search, searchable, scn.sweep_width_m)
    return MissionPlanSet(
        scenario=scn,
        plans=plans,
        searchable=searchable,
        keepout=dec.keepout,
        balance=partition.balance(pieces),
        coverage_fraction=cov,
        planning_time_s=time.perf_counter() - t0,
    )
