"""
route_image.py — Headless route rendering: save the tested route as a PNG.

Used by ``--test-route --store-resulting-route-image``: the route the
GlobalRoutePlanner traced from the input waypoints (see planner.py) is
drawn as red polylines on a fully transparent background (no map), using
the same plot-coordinate transform as the GUI window. Segments the planner
could not trace are drawn as dashed red lines between the corresponding
input waypoints — the same convention as the GUI test overlay. The figure
is rendered with the Agg backend, so no display is needed.
"""

from __future__ import annotations

from typing import TYPE_CHECKING, List

import matplotlib
import numpy as np

from .route import Route

if TYPE_CHECKING:  # pragma: no cover - typing only (avoids a carla import)
    from .planner import RouteTestResult


def save_planned_route_image(
    result: "RouteTestResult",
    route: Route,
    output_path: str,
    dpi: int = 150,
) -> None:
    """Save the route planner's output as a PNG on a transparent background.

    Args:
        result: The RouteTestResult of the just-run route test. Each
            segment's traced points (CARLA coordinates, 1 m hops) become a
            red polyline; a segment without traced points is drawn as a
            dashed red line between its two input waypoints.
        route: The input route — only used for the dashed fallback lines.
        output_path: Where to write the PNG.
        dpi: Output resolution.

    The image is cropped to the drawn lines (with a small padding); the
    figure is rendered headlessly (Agg backend) and closed again.
    """
    solid: List[np.ndarray] = []
    dashed: List[np.ndarray] = []
    for seg in result.segments:
        if seg.points:
            # seg.points are CARLA coordinates (x, y); the plot shows
            # (y_carla, x_carla) — the same transform as the GUI overlay.
            solid.append(np.array([Route.carla_to_plot(x, y) for x, y in seg.points]))
        else:
            i = seg.start_index
            if i + 1 >= len(route.waypoints):
                continue  # defensive: route edited while the test ran
            a = Route.waypoint_to_plot(route.waypoints[i])
            b = Route.waypoint_to_plot(route.waypoints[i + 1])
            dashed.append(np.array([a, b]))

    if not solid and not dashed:
        raise ValueError("the test result has no segments to draw")

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(12, 8))
    fig.patch.set_alpha(0.0)  # transparent figure background
    ax.set_facecolor("none")  # transparent axes background
    ax.axis("off")
    ax.set_aspect("equal")

    for pts in solid:
        ax.plot(
            pts[:, 0],
            pts[:, 1],
            color="red",
            linewidth=2.0,
            solid_capstyle="round",
            solid_joinstyle="round",
            zorder=5,
        )
    for pts in dashed:
        ax.plot(
            pts[:, 0],
            pts[:, 1],
            color="red",
            linewidth=2.0,
            linestyle=(0, (4, 3)),
            zorder=5,
        )

    fig.savefig(
        output_path,
        dpi=dpi,
        transparent=True,
        bbox_inches="tight",
        pad_inches=0.1,
    )
    plt.close(fig)
