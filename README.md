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

*Three aircraft, a 400 km² search area, a firing range and a wind farm inside
it, and a port control zone across the route out. The far edge is beyond the
50 km radio range, so the planner turned TERN-3's tracks north–south (purple).
That way each trip out of radio contact lasts under 4 minutes instead of 44.*

**[Design memo](docs/DESIGN_MEMO.md)**: a one-page summary of the problem, key decisions, alternatives I rejected, what I tested, and what I would do next.

**Headline results**
* **Constraint-driven optimization:** for each aircraft the planner tries 13
  track angles. It keeps the lowest-energy plan that meets every constraint:
  energy reserve, no-fly clearance, and radio silence under 10 minutes.
* **Wind-aware energy model**, checked against the autonomy simulator: the
  prediction is within 5 % of the energy actually used.
* **Monte Carlo trade study** ([docs/trade_study.md](docs/trade_study.md)):
  fleet size × track spacing → probability of finding the survivor, time to
  find, and energy. It showed that the coverage requirement alone doesn't
  capture what matters (see below).

## Architecture

Each module matches one component of the `MissionPlanning` part in the SysML
model (`sar-uas-mbse/model/20_logical_architecture.sysml`) and satisfies one
requirement:

| Module | SysML component | Requirement | What it does |
|---|---|---|---|
| `partition.py` | AreaPartitioner | SYS-MP-002 | Rotates the area to its long axis and finds equal-area cut lines by bisection |
| `coverage.py` | CoveragePlanner | SYS-MP-001 | Boustrophedon tracks at 0.8 × sensor sweep width, clipped around keep-outs |
| `deconflict.py` | RouteDeconflictor | SYS-MP-003 | Visibility graph + Dijkstra around no-fly zones buffered by 200 m |
| `energy.py` | EnergyChecker | SYS-MP-004, SYS-MP-008 | VTOL + cruise + turn energy with wind-triangle ground speeds; rejects plans above 80 % of usable energy |
| `link.py` | LinkRangeChecker | SYS-MP-005 | Splits legs at the range circle, declares planned link-loss windows (≤ 600 s), places a rally point with room to loiter |
| `export.py` | PlanExporter | SYS-MP-007 | Writes ICD-002 v1.1 JSON and validates it against the JSON Schema |
| `mission.py` | MissionPlanning | SYS-MP-006 | Track-angle search and constraint checks; returns the best feasible plan |
| `analysis.py`, `trade.py` | — (analysis) | supports STK-001 | Monte Carlo time-to-detect and the spacing × fleet trade study |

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

## Trade study: what "good enough" really means

![trade study](docs/trade_study.png)

SYS-MP-001 asks for 95 % coverage. The study (2,000 simulated survivors per
design point) shows the baseline meets it easily (99.9 %). But only **56 %**
of survivors are found within 2 hours, the survival window that motivated
the whole system (STK-001).

* Widening track spacing from 0.8 to **1.0 × sweep width** still meets
  SYS-MP-001 (98.8 %) and raises P(found ≤ 2 h) to **62 %**. That's a free
  improvement, recommended to the design review as CP-005.
* No feasible design finds 90 % of survivors in 2 hours over 400 km² with 3
  aircraft. The gap is in fleet size and area, not tuning. This is the kind
  of result that goes back to the stakeholders in a CONOPS update.

## Requirement verification

| Requirement | Threshold | Measured |
|---|---|---|
| SYS-MP-001 coverage | ≥ 95 % | 98.8 % worst aircraft, 3 scenarios |
| SYS-MP-002 partition balance | ≤ 15 % | 0.0 % (incl. a concave L-shaped area) |
| SYS-MP-003 no-fly clearance | ≥ 200 m | 203 m |
| SYS-MP-004 energy reserve | ≤ 80 % used | 57 % worst accepted (in wind); 119 % case correctly rejected |
| SYS-MP-005 planned link-loss windows ≤ 600 s + rally point | declared and placed | 40 windows, longest 253 s (with wind); all rally points valid |
| SYS-MP-006 planning time, 3 aircraft / 400 km² | ≤ 60 s | 0.3 s (≤ 1.5 s with the 13-angle search active) |
| SYS-MP-007 ICD-002 v1.1 export | schema-valid | all plans valid, lat/lon round-trip < 0.1 m |
| SYS-MP-008 wind-aware energy | used in prediction | +13 % energy predicted in a 10 m/s wind; ≤ 5 % vs. simulator |

`pytest --evidence verification/results.json` writes these results to a file
that `sar-uas-mbse/tools/trace.py` reads to update the traceability matrix.

## Run it

```bash
pip install -r requirements.txt
pytest                                                  # 26 tests, ~5 s
python -m planner scenarios/coastal_a.yaml --out out/   # summary, 3 ICD-002 plans, plan.png
python -m planner scenarios/coastal_a_wind.yaml         # same mission, 10 m/s wind
python -m planner scenarios/single_aircraft_overreach.yaml   # rejected: 119 % energy (exit code 2)
python -m planner.trade scenarios/max_area_400km2.yaml --out docs/   # trade study, ~20 s
```

## Known limitations

* Survivors are spread uniformly over the area. Real SAR planning uses a
  drift-based probability map, which would be the next step for the trade study.
* Partitioning assumes all aircraft are identical (trade study TS-4).
* The energy model ignores climb and changes in wind along the route.
