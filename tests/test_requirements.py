"""Verification tests for the Mission Planning system requirements (SYS-MP-001 ... 007).

Each test is tagged with the requirement it closes and records the measured
value, so the traceability matrix in sar-uas-mbse can show requirement ->
threshold -> measured result.
"""
from __future__ import annotations

import copy
import json
import math
from functools import lru_cache
from pathlib import Path

import jsonschema
import numpy as np
import pytest
from shapely.geometry import LineString, Point, Polygon

from planner import Scenario, plan_mission
from planner import export as exporter
from planner.partition import balance, partition

SCEN = Path(__file__).resolve().parent.parent / "scenarios"
FEASIBLE = ["coastal_a", "coastal_a_wind", "two_aircraft", "max_area_400km2"]


@lru_cache(maxsize=None)
def planned(name: str):
    return plan_mission(Scenario.from_yaml(SCEN / f"{name}.yaml"))


def legs(route):
    return [(route[i], route[i + 1]) for i in range(len(route) - 1)]


# ------------------------------------------------------------------ SYS-MP-001
@pytest.mark.req("SYS-MP-001")
def test_sys_mp_001_coverage(measure):
    worst = 1.0
    for name in FEASIBLE:
        ps = planned(name)
        assert ps.coverage_fraction >= 0.95, f"{name}: {ps.coverage_fraction:.3f}"
        worst = min(worst, ps.coverage_fraction, *(p.coverage_fraction for p in ps.plans))
        for p in ps.plans:
            assert p.coverage_fraction >= 0.95, f"{name}/{p.vehicle_id}: {p.coverage_fraction:.3f}"
    measure("min_coverage", worst)


# ------------------------------------------------------------------ SYS-MP-002
CONCAVE = Polygon([(0, 0), (20000, 0), (20000, 6000), (8000, 6000), (8000, 15000), (0, 15000)])


@pytest.mark.req("SYS-MP-002")
def test_sys_mp_002_partition_balance(measure):
    worst = 0.0
    for name in FEASIBLE:
        worst = max(worst, planned(name).balance)
    for n in (1, 2, 3):
        pieces = partition(CONCAVE, n)
        assert len(pieces) == n
        assert math.isclose(sum(p.area for p in pieces), CONCAVE.area, rel_tol=1e-9)
        worst = max(worst, balance(pieces))
    assert worst <= 0.15
    measure("max_area_deviation", worst)


# ------------------------------------------------------------------ SYS-MP-003
@pytest.mark.req("SYS-MP-003")
def test_sys_mp_003_nfz_clearance(measure):
    min_clear = math.inf
    for name in FEASIBLE:
        ps = planned(name)
        for p in ps.plans:
            for a, b in legs(p.route):
                seg = LineString([a, b]) if a != b else Point(a)
                for z in ps.scenario.no_fly_zones:
                    min_clear = min(min_clear, seg.distance(z))
    assert min_clear >= 200.0, f"closest approach {min_clear:.1f} m"
    measure("min_nfz_clearance_m", min_clear)


# ------------------------------------------------------------------ SYS-MP-004
@pytest.mark.req("SYS-MP-004")
def test_sys_mp_004_energy_reserve(tmp_path, measure):
    worst = 0.0
    for name in FEASIBLE:
        for p in planned(name).plans:
            assert p.status == "ACCEPTED"
            assert p.estimate.fraction <= 0.8
            worst = max(worst, p.estimate.fraction)

    # Negative case: one aircraft over 400 km^2 must be rejected and never exported.
    ps = planned("single_aircraft_overreach")
    assert [p.status for p in ps.plans] == ["REJECTED"]
    assert "SYS-MP-004" in ps.plans[0].reasons[0]
    assert exporter.export(ps, tmp_path) == []

    # Interface backstop: ICD-002 schema itself refuses energyFraction > 0.8.
    good = planned("two_aircraft")
    doc = exporter.to_icd002(good, good.plans[0])
    doc["predicted"]["energyFraction"] = 0.85
    with pytest.raises(exporter.PlanExportError):
        exporter.validate(doc)
    measure("max_energy_fraction_accepted", worst)
    measure("overreach_energy_fraction", ps.plans[0].estimate.fraction)


# ------------------------------------------------------------------ SYS-MP-005
@pytest.mark.req("SYS-MP-005")
def test_sys_mp_005_link_range_and_rally(measure):
    longest = 0.0
    n_windows = 0
    for name in FEASIBLE:
        ps = planned(name)
        scn = ps.scenario
        for p in ps.plans:
            route = p.route
            # Independent check: sample each leg densely and compare with the planner's flags.
            expected = []
            for i, (a, b) in enumerate(legs(route)):
                ts = np.linspace(0, 1, 50)
                d = [math.hypot(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])) for t in ts]
                if max(d) > scn.link_range_m:
                    expected.append(i)
            assert p.out_of_link_legs == expected
            # Every out-of-range leg lies inside a declared window, and no window is too long.
            covered = {i for w in p.link_windows for i in range(w["fromSeq"], w["toSeq"])}
            assert set(expected) == covered
            for w in p.link_windows:
                assert w["predictedDuration_s"] <= 600.0
                longest = max(longest, w["predictedDuration_s"])
            n_windows += len(p.link_windows)

            r = Point(p.rally)
            assert math.hypot(*p.rally) <= scn.link_range_m
            for z in scn.no_fly_zones:
                assert r.distance(z) >= scn.nfz_buffer_m + 300  # room to loiter (finding F-5)
    # coastal_a's far edge is beyond 50 km, so windows must actually be declared.
    assert any(p.link_windows for p in planned("coastal_a").plans)
    measure("planned_windows", n_windows)
    measure("longest_window_s", longest)


def test_mp_005_long_axis_tracks_would_break_silence_limit():
    """Why the orientation search exists: coastal_a TERN-3 with tracks forced along the
    long axis would be out of radio contact for about 45 minutes in one stretch."""
    scn = Scenario.from_yaml(SCEN / "coastal_a.yaml")
    scn.orientation_step_deg = 0
    p = plan_mission(scn).plans[2]
    assert p.status == "REJECTED"
    assert "SYS-MP-005" in p.reasons[0]
    assert max(w["predictedDuration_s"] for w in p.link_windows) > 1800
    assert planned("coastal_a").plans[2].status == "ACCEPTED"


# ------------------------------------------------------------------ SYS-MP-006
@pytest.mark.req("SYS-MP-006")
def test_sys_mp_006_planning_time(measure):
    scn = Scenario.from_yaml(SCEN / "max_area_400km2.yaml")
    assert scn.n_aircraft == 3
    assert scn.search_area.area >= 400e6 * 0.999
    ps = plan_mission(scn)
    assert ps.accepted
    assert ps.planning_time_s <= 60.0
    measure("planning_time_s", ps.planning_time_s)


# ------------------------------------------------------------------ SYS-MP-007
# ------------------------------------------------------------------ SYS-MP-008
@pytest.mark.req("SYS-MP-008")
def test_sys_mp_008_wind_energy(measure):
    from planner.energy import estimate, ground_speed
    from planner.scenario import Aircraft

    ac = Aircraft(turn_energy_wh_per_rad=0, vtol_energy_wh=0)
    V = ac.cruise_speed_mps
    # Closed-form cases: head/tail/cross wind on a single leg.
    assert ground_speed((0, 0), (1000, 0), V, (-10, 0)) == pytest.approx(15.0)
    assert ground_speed((0, 0), (1000, 0), V, (10, 0)) == pytest.approx(35.0)
    assert ground_speed((0, 0), (1000, 0), V, (0, 10)) == pytest.approx(math.sqrt(V**2 - 100))
    # Out-and-back always costs more in wind than in still air.
    route = [(0, 0), (30_000, 0), (0, 0)]
    still = estimate(route, ac).energy_wh
    windy = estimate(route, ac, (8, 0)).energy_wh
    assert windy == pytest.approx(still * V**2 / (V**2 - 64), rel=1e-9)
    # Planner uses the forecast: same geometry, wind raises the prediction.
    calm, wind = planned("coastal_a"), planned("coastal_a_wind")
    rise = max(w.estimate.energy_wh / c.estimate.energy_wh - 1 for c, w in zip(calm.plans, wind.plans))
    assert rise > 0.02
    assert wind.accepted
    measure("max_energy_increase_in_10mps_wind", rise)


@pytest.mark.req("SYS-MP-007")
def test_sys_mp_007_icd002_schema(tmp_path, measure):
    schema = json.loads(exporter.SCHEMA_PATH.read_text())
    n = 0
    for name in FEASIBLE:
        ps = planned(name)
        for f in exporter.export(ps, tmp_path / name):
            doc = json.loads(f.read_text())
            jsonschema.validate(doc, schema, cls=jsonschema.Draft202012Validator)
            assert doc["version"] == "1.1" and "plannedLinkLoss" in doc and "forecastWind" in doc
            n += 1
            # Round trip: exported lat/lon lands back on the planned point (< 0.1 m).
            plan = next(p for p in ps.plans if p.vehicle_id == doc["vehicleId"])
            for wp, (pt, leg_type) in zip(doc["waypoints"], plan.waypoints):
                x, y = ps.scenario.frame.to_xy(wp["lat"], wp["lon"])
                assert math.dist((x, y), pt) < 0.1
                assert wp["legType"] == leg_type
    bad = copy.deepcopy(doc)
    del bad["rallyPoint"]
    with pytest.raises(exporter.PlanExportError):
        exporter.validate(bad)
    measure("plans_validated", n)
