"""Unit tests for planner building blocks."""
import math

import pytest
from shapely.geometry import LineString, Polygon, box

from planner.coverage import boustrophedon, coverage_fraction, heading_change, lanes
from planner.deconflict import Deconflictor
from planner.energy import estimate
from planner.link import out_of_range_legs, rally_point
from planner.partition import long_axis_angle, partition
from planner.scenario import Aircraft, LocalFrame


def test_local_frame_round_trip():
    f = LocalFrame(50.33, -4.63)
    for x, y in [(0, 0), (10_000, -40_000), (-25_000, 5_000)]:
        lat, lon = f.to_latlon(x, y)
        assert math.dist(f.to_xy(lat, lon), (x, y)) < 1e-6


def test_local_frame_distance_accuracy():
    # 1 degree of latitude is ~111.2 km
    f = LocalFrame(50.0, 0.0)
    _, y = f.to_xy(51.0, 0.0)
    assert y == pytest.approx(111_195, rel=1e-3)


def test_long_axis_of_rotated_rectangle():
    rect = Polygon([(0, 0), (10, 10), (8, 12), (-2, 2)])
    assert math.degrees(long_axis_angle(rect)) % 180 == pytest.approx(45, abs=1e-6)


def test_partition_equal_areas_on_triangle():
    tri = Polygon([(0, 0), (30_000, 0), (0, 10_000)])
    pieces = partition(tri, 3)
    for p in pieces:
        assert p.area == pytest.approx(tri.area / 3, rel=1e-4)


def test_partition_rejects_zero_aircraft():
    with pytest.raises(ValueError):
        partition(box(0, 0, 1, 1), 0)


def test_lanes_split_around_obstacle():
    region = box(0, 0, 10_000, 2_000)
    hole = box(4_000, 0, 6_000, 2_000)
    tracks = lanes(region, region.difference(hole), 500)
    assert len(tracks) == 4
    assert all(len(t) == 2 for t in tracks)


def test_boustrophedon_alternates_direction():
    tracks = [[((0, 0), (10, 0))], [((0, 1), (10, 1))], [((0, 2), (10, 2))]]
    pts = boustrophedon(tracks, reverse_order=False, flip_first=False)
    assert pts == [(0, 0), (10, 0), (10, 1), (0, 1), (0, 2), (10, 2)]


def test_coverage_full_and_partial():
    area = box(0, 0, 1000, 1000)
    full = [[(0, y), (1000, y)] for y in range(250, 1000, 500)]
    assert coverage_fraction(full, area, 500) == pytest.approx(1.0)
    half = [[(0, 250), (1000, 250)]]
    assert coverage_fraction(half, area, 500) == pytest.approx(0.5)


def test_heading_change_square():
    sq = [(0, 0), (1, 0), (1, 1), (0, 1), (0, 0)]
    assert heading_change(sq) == pytest.approx(3 * math.pi / 2)


def test_deconflictor_routes_around_and_keeps_clearance():
    nfz = box(-1000, -1000, 1000, 1000)
    dec = Deconflictor([nfz], 200)
    path = dec.path((-5000, 0), (5000, 0))
    assert len(path) > 2
    line = LineString(path)
    assert line.distance(nfz) >= 200
    # Detour should be near-optimal: no more than 15 % longer than straight line.
    assert line.length < 1.15 * 10_000


def test_deconflictor_straight_when_clear():
    dec = Deconflictor([box(0, 5000, 100, 5100)], 200)
    assert dec.path((0, 0), (1000, 0)) == [(0, 0), (1000, 0)]


def test_energy_model_arithmetic():
    ac = Aircraft(cruise_speed_mps=25, cruise_power_w=450, usable_energy_wh=4000, vtol_energy_wh=150,
                  turn_energy_wh_per_rad=0)
    est = estimate([(0, 0), (90_000, 0)], ac)  # 90 km at 25 m/s = 1 h
    assert est.duration_s == pytest.approx(3600)
    assert est.energy_wh == pytest.approx(150 + 450)
    assert est.fraction == pytest.approx(600 / 4000)


def test_out_of_range_legs():
    pts = [(0, 0), (40_000, 0), (60_000, 0), (30_000, 0)]
    assert out_of_range_legs(pts, (0, 0), 50_000) == [1, 2]


def test_rally_point_pulled_in_range_and_out_of_nfz():
    region = box(-2000, -70_000, 2000, -60_000)  # centroid 65 km out
    nfz = box(-1000, -41_000, 1000, -39_000)  # sits right where the rally would go
    dec = Deconflictor([nfz], 200)
    r = rally_point(region, (0, 0), 40_000, dec)
    assert math.hypot(*r) <= 40_000 + 1e-6
    assert dec.point_clear(r)


def test_link_loss_windows_group_consecutive_legs():
    from planner.link import link_loss_windows
    pts = [(0, 0), (60_000, 0), (40_000, 0), (45_000, 0), (60_000, 0), (0, 0)]
    times = [10, 20, 30, 40, 50]
    w = link_loss_windows(pts, times, (0, 0), 50_000)
    assert w == [{"fromSeq": 0, "toSeq": 2, "predictedDuration_s": 30.0},
                 {"fromSeq": 3, "toSeq": 5, "predictedDuration_s": 90.0}]


def test_split_at_range_isolates_silent_portion():
    from planner.link import out_of_range_legs, split_at_range
    pts = split_at_range([(0, -40_000), (0, -60_000), (1000, -40_000)], (0, 0), 50_000)
    assert len(pts) == 5
    assert out_of_range_legs(pts, (0, 0), 50_000) == [1, 2]
    assert math.hypot(*pts[1]) == pytest.approx(50_000, abs=0.02)


def test_effectiveness_matches_coverage():
    """Monte Carlo POD should agree with geometric coverage (the detector almost never
    misses a target that passes through the middle of the swath)."""
    from planner import Scenario, plan_mission
    from planner.analysis import effectiveness
    from pathlib import Path
    scn = Scenario.from_yaml(Path(__file__).resolve().parent.parent / "scenarios" / "two_aircraft.yaml")
    ps = plan_mission(scn)
    e = effectiveness(ps, n_targets=800, seed=1)
    assert abs(e.pod - ps.coverage_fraction) < 0.02
    assert 0 < e.t50_min < e.t90_min
