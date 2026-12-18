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
    track_angle_deg: float = 0.0
    link_windows: list[dict] = field(default_factory=list)
    candidates_evaluated: int = 1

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


def _candidate(scn: Scenario, vid: str, region: BaseGeometry, flyable: BaseGeometry, dec: Deconflictor,
               searchable: BaseGeometry, theta: float | None) -> VehiclePlan | None:
    gcs: XY = (0.0, 0.0)
    tracks = coverage.lanes(region, flyable, scn.track_spacing_m, theta)
    if not tracks:
        return None
    # Pick the lawnmower entry corner that minimises transit + return distance.
    best = None
    for rev in (False, True):
        for flip in (False, True):
            pts = coverage.boustrophedon(tracks, rev, flip)
            cost = math.dist(gcs, pts[0]) + math.dist(pts[-1], gcs)
            if best is None or cost < best[0]:
                best = (cost, pts)
    search_pts = _bridge(dec, best[1])
    R = scn.link_range_m
    legs = [
        Leg(link.split_at_range(dec.path(gcs, search_pts[0]), gcs, R), "TRANSIT"),
        Leg(link.split_at_range(search_pts, gcs, R), "SEARCH"),
        Leg(link.split_at_range(dec.path(search_pts[-1], gcs), gcs, R), "RETURN"),
    ]
    plan = VehiclePlan(vid, region, legs, (0.0, 0.0), None, [], 0.0)
    route = plan.route
    est = energy.estimate(route, scn.aircraft, scn.wind)
    plan.estimate = est
    plan.out_of_link_legs = link.out_of_range_legs(route, gcs, scn.link_range_m)
    plan.link_windows = link.link_loss_windows(route, energy.leg_times(route, scn.aircraft, scn.wind),
                                               gcs, scn.link_range_m)
    plan.coverage_fraction = coverage.coverage_fraction([search_pts], region.intersection(searchable),
                                                        scn.sweep_width_m)
    plan.track_angle_deg = math.degrees(theta if theta is not None else partition.long_axis_angle(region)) % 180
    if not est.within_reserve(scn.energy_reserve_fraction):
        plan.reasons.append(f"predicted energy {est.fraction:.0%} of usable exceeds "
                            f"{1 - scn.energy_reserve_fraction:.0%} limit (SYS-MP-004)")
    long_windows = [w for w in plan.link_windows if w["predictedDuration_s"] > scn.max_planned_silence_s]
    if long_windows:
        worst = max(w["predictedDuration_s"] for w in long_windows)
        plan.reasons.append(f"planned link-loss window of {worst:.0f} s exceeds "
                            f"{scn.max_planned_silence_s:.0f} s limit (SYS-MP-005)")
    if plan.reasons:
        plan.status = "REJECTED"
    return plan


def plan_vehicle(scn: Scenario, vid: str, region: BaseGeometry, dec: Deconflictor,
                 searchable: BaseGeometry) -> VehiclePlan:
    """Search track orientations; return the lowest-energy plan that meets every constraint.

    The region's long axis (fewest turns) is always tried first. Other angles
    matter when a constraint, such as the 600 s link-loss limit, rules the long
    axis out. Running tracks *towards* the edge of radio range, rather than along
    it, keeps each out-of-range excursion short.
    """
    # Clip tracks a couple of metres outside the keep-out so track ends are strictly clear
    # (a point exactly on the keep-out boundary would count as intersecting it).
    flyable = region.difference(dec.keepout.buffer(CLIP_MARGIN_M)) if dec.keepout is not None else region
    thetas: list[float | None] = [None]
    if scn.orientation_step_deg > 0:
        n = int(round(180 / scn.orientation_step_deg))
        thetas += [math.radians(k * scn.orientation_step_deg) for k in range(n)]
    cands = [c for th in thetas if (c := _candidate(scn, vid, region, flyable, dec, searchable, th)) is not None]
    if not cands:
        raise RuntimeError(f"{vid}: region has no flyable track")
    ok = [c for c in cands if c.status == "ACCEPTED"]
    # Within 1 % of the best energy, prefer the default long-axis candidate (stable, fewest turns).
    pool = ok or cands
    best_e = min(c.estimate.energy_wh for c in pool)
    choice = next(c for c in pool if c.estimate.energy_wh <= best_e * 1.01)
    choice.rally = link.rally_point(region, (0.0, 0.0), scn.rally_range_fraction * scn.link_range_m, dec)
    choice.candidates_evaluated = len(cands)
    return choice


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
