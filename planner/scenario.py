"""Scenario definition: search tasking, airspace, fleet and sensor parameters."""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path

import yaml
from shapely.geometry import Point, Polygon

EARTH_RADIUS_M = 6_371_000.0


@dataclass(frozen=True)
class LocalFrame:
    """East-North-Up tangent frame centred on the launch point.

    Equirectangular approximation: < 0.1 % distance error over the ~100 km
    extent of a coastal search, which is well inside the 200 m NFZ buffer.
    """

    lat0: float
    lon0: float

    def to_xy(self, lat: float, lon: float) -> tuple[float, float]:
        x = math.radians(lon - self.lon0) * EARTH_RADIUS_M * math.cos(math.radians(self.lat0))
        y = math.radians(lat - self.lat0) * EARTH_RADIUS_M
        return x, y

    def to_latlon(self, x: float, y: float) -> tuple[float, float]:
        lat = self.lat0 + math.degrees(y / EARTH_RADIUS_M)
        lon = self.lon0 + math.degrees(x / (EARTH_RADIUS_M * math.cos(math.radians(self.lat0))))
        return lat, lon

    def polygon(self, latlon: list[list[float]]) -> Polygon:
        return Polygon([self.to_xy(lat, lon) for lat, lon in latlon])


@dataclass
class Aircraft:
    """Performance model for one TERN air vehicle (defaults match the SysML reference config)."""

    cruise_speed_mps: float = 25.0
    cruise_power_w: float = 450.0
    usable_energy_wh: float = 4000.0
    vtol_energy_wh: float = 150.0  # vertical take-off + transition + landing
    turn_energy_wh_per_rad: float = 0.4  # extra energy per radian of heading change


@dataclass
class Scenario:
    name: str
    launch_lat: float
    launch_lon: float
    search_area_ll: list[list[float]]
    no_fly_zones_ll: list[list[list[float]]] = field(default_factory=list)
    n_aircraft: int = 3
    aircraft: Aircraft = field(default_factory=Aircraft)
    sweep_width_m: float = 600.0
    track_spacing_factor: float = 0.8  # spacing = factor x sweep width (SYS-MP-001 rationale)
    altitude_m: float = 120.0
    nfz_buffer_m: float = 200.0  # SYS-MP-003
    link_range_m: float = 50_000.0  # ICD-001 nominal range
    rally_range_fraction: float = 0.8  # rally point placed at <= 80 % of link range (risk R-1)
    energy_reserve_fraction: float = 0.2  # SYS-MP-004
    wind: tuple[float, float] = (0.0, 0.0)  # forecast, m/s east/north (SYS-MP-008)
    max_planned_silence_s: float = 600.0  # SYS-MP-005 rev C
    orientation_step_deg: float = 15.0  # track-orientation search resolution (0 disables search)
    description: str = ""

    # ----------------------------------------------------------------- derived geometry
    @property
    def frame(self) -> LocalFrame:
        return LocalFrame(self.launch_lat, self.launch_lon)

    @property
    def launch_xy(self) -> Point:
        return Point(0.0, 0.0)

    @property
    def search_area(self) -> Polygon:
        return self.frame.polygon(self.search_area_ll)

    @property
    def no_fly_zones(self) -> list[Polygon]:
        return [self.frame.polygon(z) for z in self.no_fly_zones_ll]

    @property
    def track_spacing_m(self) -> float:
        return self.track_spacing_factor * self.sweep_width_m

    @classmethod
    def from_yaml(cls, path: str | Path) -> "Scenario":
        d = yaml.safe_load(Path(path).read_text())
        ac = Aircraft(**d.pop("aircraft", {}))
        if "wind" in d:
            d["wind"] = (float(d["wind"]["east"]), float(d["wind"]["north"]))
        launch = d.pop("launch")
        return cls(
            name=d.pop("name", Path(path).stem),
            launch_lat=launch["lat"],
            launch_lon=launch["lon"],
            search_area_ll=d.pop("search_area"),
            no_fly_zones_ll=[z["polygon"] for z in d.pop("no_fly_zones", [])],
            aircraft=ac,
            **d,
        )
