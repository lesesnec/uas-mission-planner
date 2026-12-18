"""PlanExporter (SYS-MP-007): serialize plans to ICD-002 MissionPlan JSON and validate."""
from __future__ import annotations

import json
from pathlib import Path

import jsonschema

from .mission import MissionPlanSet, VehiclePlan

SCHEMA_PATH = Path(__file__).resolve().parent.parent / "interfaces" / "icd-002-mission-plan.schema.json"
_SCHEMA = json.loads(SCHEMA_PATH.read_text())
_VALIDATOR = jsonschema.Draft202012Validator(_SCHEMA)


class PlanExportError(ValueError):
    pass


def to_icd002(plan_set: MissionPlanSet, plan: VehiclePlan, seq: int = 1) -> dict:
    scn = plan_set.scenario
    f = scn.frame

    def ll(p, alt=None):
        lat, lon = f.to_latlon(*p)
        d = {"lat": round(lat, 7), "lon": round(lon, 7)}
        if alt is not None:
            d["alt_m"] = alt
        return d

    doc = {
        "icd": "ICD-002",
        "version": "1.1",
        "header": {"senderId": "GCS-1", "seq": seq, "timestamp": 0.0},
        "planId": f"{scn.name}-{plan.vehicle_id}",
        "vehicleId": plan.vehicle_id,
        "launch": {"lat": scn.launch_lat, "lon": scn.launch_lon, "alt_m": 0},
        "waypoints": [
            {"seq": i, **ll(p, scn.altitude_m), "legType": t} for i, (p, t) in enumerate(plan.waypoints)
        ],
        "rallyPoint": ll(plan.rally, scn.altitude_m + 30),
        "searchArea": [list(pt) for pt in scn.search_area_ll],
        "noFlyZones": [[list(pt) for pt in z] for z in scn.no_fly_zones_ll],
        "plannedLinkLoss": plan.link_windows,
        "forecastWind": {"east_mps": scn.wind[0], "north_mps": scn.wind[1]},
        "constraints": {
            "nfzBuffer_m": scn.nfz_buffer_m,
            "linkRange_m": scn.link_range_m,
            "trackSpacing_m": scn.track_spacing_m,
            "energyReserveFraction": scn.energy_reserve_fraction,
        },
        "predicted": {
            "distance_m": round(plan.estimate.distance_m, 1),
            "duration_s": round(plan.estimate.duration_s, 1),
            "energy_Wh": round(plan.estimate.energy_wh, 1),
            "energyFraction": round(plan.estimate.fraction, 4),
            "coverageFraction": round(plan.coverage_fraction, 4),
            "outOfLinkLegs": plan.out_of_link_legs,
        },
    }
    return doc


def validate(doc: dict) -> None:
    errors = sorted(_VALIDATOR.iter_errors(doc), key=lambda e: list(e.path))
    if errors:
        msg = "; ".join(f"{'/'.join(map(str, e.path)) or '<root>'}: {e.message}" for e in errors[:5])
        raise PlanExportError(f"ICD-002 validation failed: {msg}")


def export(plan_set: MissionPlanSet, outdir: Path) -> list[Path]:
    """Write one ICD-002 file per ACCEPTED plan. Rejected plans are never exported."""
    outdir.mkdir(parents=True, exist_ok=True)
    paths = []
    for i, plan in enumerate(plan_set.plans, start=1):
        if plan.status != "ACCEPTED":
            continue
        doc = to_icd002(plan_set, plan, seq=i)
        validate(doc)
        p = outdir / f"{doc['planId']}.json"
        p.write_text(json.dumps(doc, indent=1))
        paths.append(p)
    return paths
