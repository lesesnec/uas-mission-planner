# uas-mission-planner

**A constraint-aware search planner for a fleet of up to three maritime
search-and-rescue drones. It splits the search area evenly across aircraft,
lays parallel search tracks, routes around no-fly zones, and checks energy and
radio range. It exports plans in a schema-validated interface format.**

This is the second of three linked repositories:

| Repo | What it is |
|---|---|
| [`sar-uas-mbse`](https://github.com/lesesnec/sar-uas-mbse) | CONOPS → requirements → SysML v2 architecture → interfaces → traceability |
| **`uas-mission-planner`** (this repo) | Mission Planning function (ICD-002 producer) |
| [`uas-mission-autonomy`](https://github.com/lesesnec/uas-mission-autonomy) | Mission Autonomy + C2 that fly these plans (ICD-002 consumer) |

![coastal_a plan](docs/coastal_a.png)

*Three aircraft, 400 km² search area, a firing range and a wind farm inside it,
and a port control zone across the route out. The far edge is beyond the 50 km
radio range. Planned in 0.12 s with 99.9 % coverage.*

## Architecture

Each module matches one component of the `MissionPlanning` part in the SysML
model (`sar-uas-mbse/model/20_logical_architecture.sysml`) and satisfies one
requirement:

| Module | SysML component | Requirement | What it does |
|---|---|---|---|
| `partition.py` | AreaPartitioner | SYS-MP-002 | Rotates the area to its long axis and finds equal-area cut lines by bisection |
| `coverage.py` | CoveragePlanner | SYS-MP-001 | Boustrophedon tracks at 0.8 × sensor sweep width, clipped around keep-outs |
| `deconflict.py` | RouteDeconflictor | SYS-MP-003 | Visibility graph + Dijkstra around no-fly zones buffered by 200 m |
| `energy.py` | EnergyChecker | SYS-MP-004 | VTOL + cruise + turn energy; rejects plans above 80 % of usable energy |
| `link.py` | LinkRangeChecker | SYS-MP-005 | Flags legs beyond link range; places a rally point inside 80 % of range and outside all zones |
| `export.py` | PlanExporter | SYS-MP-007 | Writes ICD-002 JSON and validates it against the JSON Schema |
| `mission.py` | MissionPlanning | SYS-MP-006 | Runs the pipeline end to end and reports timing |

Some design details worth noting:

* **A safety margin for buffer geometry.** Shapely draws round buffer corners as
  straight chords, which sit up to 3.9 m inside the true 200 m arc. The keep-out
  is inflated by 5 m to cover this. The tests check clearance against the
  *original* zone polygons with an independent distance calculation.
* **Link-range check without sampling.** Distance from the ground station is a
  convex function along a straight leg, so a leg is in range exactly when both
  of its endpoints are. The test confirms this by sampling each leg at 50 points.
* **The interface enforces the requirements too.** The ICD-002 schema caps
  `energyFraction` at 0.8 and requires a rally point. A plan that breaks either
  rule can't be exported, and the consumer can't load it.

## Requirement verification

| Requirement | Threshold | Measured |
|---|---|---|
| SYS-MP-001 coverage | ≥ 95 % | 98.8 % worst aircraft, 3 scenarios |
| SYS-MP-002 partition balance | ≤ 15 % | 0.0 % (incl. a concave L-shaped area) |
| SYS-MP-003 no-fly clearance | ≥ 200 m | 203 m |
| SYS-MP-004 energy reserve | ≤ 80 % used | 50 % worst accepted; 122 % case correctly rejected |
| SYS-MP-005 link range + rally point | flagged and placed | 11 legs flagged; all rally points valid |
| SYS-MP-006 planning time, 3 aircraft / 400 km² | ≤ 60 s | 0.03 s |
| SYS-MP-007 ICD-002 export | schema-valid | all plans valid, lat/lon round-trip < 0.1 m |

`pytest --evidence verification/results.json` writes these results to a file
that `sar-uas-mbse/tools/trace.py` reads to update the traceability matrix.

## Run it

```bash
pip install -r requirements.txt
pytest                                                  # 21 tests, < 1 s
python -m planner scenarios/coastal_a.yaml --out out/   # summary, 3 ICD-002 plans, plan.png
python -m planner scenarios/single_aircraft_overreach.yaml   # rejected: 122 % energy (exit code 2)
```

## Known limitations

* The energy model assumes still air (risk R-3 in the design review). The
  in-flight energy monitor in `uas-mission-autonomy` covers this gap.
* Partitioning assumes all aircraft are identical (trade study TS-4).
* Integration testing in `uas-mission-autonomy` found that planned out-of-range
  legs conflict with the lost-link rule (finding F-2, change proposal CP-001).
