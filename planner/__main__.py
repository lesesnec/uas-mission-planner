"""Command-line entry point.

    python -m planner scenarios/coastal_a.yaml --out out/
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

from . import export, viz
from .mission import plan_mission
from .scenario import Scenario


def summary(ps) -> str:
    scn = ps.scenario
    lines = [
        f"Scenario        : {scn.name}",
        f"Search area     : {scn.search_area.area / 1e6:.1f} km^2 ({ps.searchable.area / 1e6:.1f} km^2 searchable)",
        f"Aircraft        : {scn.n_aircraft}",
        f"Track spacing   : {scn.track_spacing_m:.0f} m (sweep width {scn.sweep_width_m:.0f} m)",
        f"Coverage        : {ps.coverage_fraction:.2%}   [SYS-MP-001 >= 95%]",
        f"Partition dev.  : {ps.balance:.2%}   [SYS-MP-002 <= 15%]",
        f"Planning time   : {ps.planning_time_s:.2f} s   [SYS-MP-006 <= 60 s]",
        "",
        f"Forecast wind   : {scn.wind[0]:+.0f} E / {scn.wind[1]:+.0f} N m/s",
        "",
        f"{'vehicle':8} {'status':9} {'tracks':>6} {'dist km':>8} {'time h':>7} {'energy':>7} {'cov':>7} "
        f"{'silent windows':>15}  rally (E,N km)",
    ]
    for p in ps.plans:
        longest = max((w["predictedDuration_s"] for w in p.link_windows), default=0)
        win = f"{len(p.link_windows)} (max {longest:.0f}s)" if p.link_windows else "none"
        lines.append(
            f"{p.vehicle_id:8} {p.status:9} {p.track_angle_deg:5.0f}° {p.estimate.distance_m / 1000:8.1f} "
            f"{p.estimate.duration_s / 3600:7.2f} {p.estimate.fraction:7.1%} {p.coverage_fraction:7.2%} {win:>15}  "
            f"({p.rally[0] / 1000:.1f}, {p.rally[1] / 1000:.1f})"
        )
        for r in p.reasons:
            lines.append(f"         ! {r}")
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m planner", description="TERN multi-UAS search planner")
    ap.add_argument("scenario", type=Path)
    ap.add_argument("--out", type=Path, default=Path("out"))
    ap.add_argument("--no-plot", action="store_true")
    args = ap.parse_args(argv)

    ps = plan_mission(Scenario.from_yaml(args.scenario))
    print(summary(ps))
    outdir = args.out / ps.scenario.name
    files = export.export(ps, outdir)
    for f in files:
        print(f"wrote {f}")
    if not args.no_plot:
        print(f"wrote {viz.plot(ps, outdir / 'plan.png')}")
    return 0 if ps.accepted else 2


if __name__ == "__main__":
    sys.exit(main())
