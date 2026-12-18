"""Unit tests for xodr_plot.route_image (Agg backend — no display needed)."""

import matplotlib

matplotlib.use("Agg")

import numpy as np
import pytest
from xodr_plot.__main__ import build_argparser
from xodr_plot.planner import RouteTestResult, SegmentResult
from xodr_plot.route import Route, Waypoint
from xodr_plot.route_image import save_planned_route_image


def _route():
    return Route(
        waypoints=[
            Waypoint(x=0.0, y=0.0, yaw=0.0),
            Waypoint(x=100.0, y=0.0, yaw=0.0),
        ]
    )


def _planned_result():
    """One segment the planner traced via a detour through CARLA (30, 30).

    The input waypoints are (0,0) -> (100,0); the planned route bulges out
    to y=30 in the middle, so the drawn image is clearly the planner output
    and not the straight input line.
    """
    points = [(0.0, 0.0), (30.0, 30.0), (100.0, 0.0)]
    seg = SegmentResult(start_index=0, ok=True, points=points, length_m=141.4)
    return RouteTestResult(segments=[seg])


def test_saved_image_shows_planned_route_not_input_line(tmp_path):
    import matplotlib.pyplot as plt

    out = tmp_path / "route.png"
    save_planned_route_image(_planned_result(), _route(), str(out))
    img = plt.imread(str(out))
    assert img.shape[2] == 4  # RGBA
    r, g, b, a = img[..., 0], img[..., 1], img[..., 2], img[..., 3]
    red_mask = (r > 0.8) & (g < 0.3) & (b < 0.3) & (a > 0.5)
    assert red_mask.any()
    assert (a == 0).mean() > 0.5  # still mostly transparent

    # Geometry: the planned route spans CARLA y in [0, 30] and x in [0, 100].
    # In plot coordinates that is 100 "tall" and 30 "wide". If the image
    # showed the input line instead, it would be ~0 wide (a 2 px line).
    ys, xs = np.nonzero(red_mask)
    width, height = xs.max() - xs.min(), ys.max() - ys.min()
    assert width >= 0.2 * height  # ~30% for the planned detour, ~0% for input


def test_failed_segment_drawn_dashed_between_input_waypoints(tmp_path):
    import matplotlib.pyplot as plt

    out = tmp_path / "route.png"
    result = RouteTestResult(
        segments=[
            SegmentResult(
                start_index=0,
                ok=False,
                reason="no path in the road network between the two waypoints",
            )
        ]
    )
    save_planned_route_image(result, _route(), str(out))
    img = plt.imread(str(out))
    r, g, b, a = img[..., 0], img[..., 1], img[..., 2], img[..., 3]
    red_mask = (r > 0.8) & (g < 0.3) & (b < 0.3) & (a > 0.5)
    assert red_mask.any()
    # The input route (0,0)->(100,0) in CARLA is vertical in plot space, so
    # the fallback line runs along pixel rows. A dashed line has empty rows
    # (gaps) in the middle of its span; a solid one would not.
    ys, xs = np.nonzero(red_mask)
    y0, y1 = ys.min(), ys.max()
    mid = slice(int(y0 + 0.1 * (y1 - y0)), int(y1 - 0.1 * (y1 - y0)))
    middle_rows = np.arange(mid.start, mid.stop)
    empty_rows = [i for i in middle_rows if not red_mask[i, :].any()]
    assert (y1 - y0) > 0
    assert len(empty_rows) > 0.05 * len(middle_rows)  # gaps in the dashes


def test_empty_result_raises(tmp_path):
    with pytest.raises(ValueError):
        save_planned_route_image(
            RouteTestResult(segments=[]), _route(), str(tmp_path / "x.png")
        )


def test_cli_flag_exists_and_defaults_false():
    args = build_argparser().parse_args(["map.xodr"])
    assert args.store_resulting_route_image is False
    args = build_argparser().parse_args(
        ["map.xodr", "--test-route", "r.xml", "--store-resulting-route-image"]
    )
    assert args.store_resulting_route_image is True
