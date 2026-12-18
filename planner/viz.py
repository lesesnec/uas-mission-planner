"""Plan visualisation (operator review picture)."""
from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Circle  # noqa: E402

from .mission import MissionPlanSet  # noqa: E402
from .partition import as_polygons  # noqa: E402

COLORS = ["#1f77b4", "#2ca02c", "#9467bd"]


def _fill(ax, geom, **kw):
    for p in as_polygons(geom):
        x, y = p.exterior.xy
        ax.fill([v / 1000 for v in x], [v / 1000 for v in y], **kw)


def _outline(ax, geom, **kw):
    for p in as_polygons(geom):
        x, y = p.exterior.xy
        ax.plot([v / 1000 for v in x], [v / 1000 for v in y], **kw)


def plot(ps: MissionPlanSet, path: Path) -> Path:
    scn = ps.scenario
    fig, ax = plt.subplots(figsize=(8.5, 9))
    _outline(ax, scn.search_area, color="black", lw=1.5, label="search area")
    for i, plan in enumerate(ps.plans):
        c = COLORS[i % len(COLORS)]
        _fill(ax, plan.region, color=c, alpha=0.08)
        for leg in plan.legs:
            xs = [p[0] / 1000 for p in leg.points]
            ys = [p[1] / 1000 for p in leg.points]
            style = {"SEARCH": dict(lw=0.6, ls="-"), "TRANSIT": dict(lw=1.4, ls="--"), "RETURN": dict(lw=1.4, ls=":")}
            ax.plot(xs, ys, color=c, **style[leg.leg_type],
                    label=f"{plan.vehicle_id} ({plan.status.lower()}, {plan.estimate.fraction:.0%} energy)"
                    if leg.leg_type == "SEARCH" else None)
        ax.plot(plan.rally[0] / 1000, plan.rally[1] / 1000, marker="*", ms=14, color=c, mec="black")
    for z in scn.no_fly_zones:
        _fill(ax, z, color="#d62728", alpha=0.45)
    if ps.keepout is not None:
        _outline(ax, ps.keepout, color="#d62728", lw=0.8, ls="--")
    ax.add_patch(Circle((0, 0), scn.link_range_m / 1000, fill=False, ls="-.", color="gray", lw=1))
    ax.add_patch(Circle((0, 0), scn.rally_range_fraction * scn.link_range_m / 1000, fill=False, ls=":", color="gray", lw=0.8))
    ax.plot(0, 0, marker="^", ms=12, color="black", label="launch / GCS")
    ax.plot([], [], color="#d62728", lw=6, alpha=0.45, label="no-fly zone (+200 m buffer dashed)")
    ax.plot([], [], ls="-.", color="gray", label="C2 link range (50 km)")
    ax.plot([], [], marker="*", ls="", color="gray", mec="black", ms=12, label="lost-link rally point")
    ax.set_aspect("equal")
    ax.set_xlabel("East (km)")
    ax.set_ylabel("North (km)")
    ax.set_title(f"{scn.name}: coverage {ps.coverage_fraction:.1%}, partition balance ±{ps.balance:.1%}, "
                 f"planned in {ps.planning_time_s:.2f} s", fontsize=10)
    ax.legend(loc="upper right", fontsize=7.5, framealpha=0.9)
    ax.grid(alpha=0.25)
    minx, miny, maxx, maxy = scn.search_area.union(scn.launch_xy.buffer(2000)).bounds
    ax.set_xlim(minx / 1000 - 8, maxx / 1000 + 8)
    ax.set_ylim(miny / 1000 - 5, maxy / 1000 + 4)
    fig.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=130)
    plt.close(fig)
    return path
