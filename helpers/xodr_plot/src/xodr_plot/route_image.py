"""
route_image.py — Headless route rendering: save a route as a standalone PNG.

Used by ``--test-route --store-resulting-route-image``: the tested route is
drawn as a red polyline on a fully transparent background (no map), reusing
the same plot-coordinate transform (``Route.waypoint_to_plot``) as the GUI
window. The figure is rendered with the Agg backend, so no display is needed.
"""

from __future__ import annotations

import matplotlib
import numpy as np

from .route import Route


def route_plot_points(route: Route) -> tuple:
    """The route's waypoints in plot coordinates, as (xs, ys) float arrays.

    Same transform the GUI window uses (see Route.waypoint_to_plot).
    """
    pts = np.array([Route.waypoint_to_plot(wp) for wp in route.waypoints])
    return pts[:, 0], pts[:, 1]


def save_route_image(route: Route, output_path: str, dpi: int = 150) -> None:
    """Save the route as a PNG: a red polyline on a transparent background.

    The image is cropped to the route itself (with a small padding); the
    figure is rendered headlessly (Agg backend) and closed again.
    """
    if len(route.waypoints) < 2:
        raise ValueError("a route image needs at least 2 waypoints")

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    xs, ys = route_plot_points(route)

    fig, ax = plt.subplots(figsize=(12, 8))
    fig.patch.set_alpha(0.0)  # transparent figure background
    ax.set_facecolor("none")  # transparent axes background
    ax.axis("off")
    ax.set_aspect("equal")

    ax.plot(
        xs,
        ys,
        color="red",
        linewidth=2.0,
        solid_capstyle="round",
        solid_joinstyle="round",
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
