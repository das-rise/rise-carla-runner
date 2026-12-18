"""Unit tests for xodr_plot.route_image (Agg backend — no display needed)."""

import matplotlib

matplotlib.use("Agg")

import pytest
from xodr_plot.__main__ import build_argparser
from xodr_plot.route import Route, Waypoint
from xodr_plot.route_image import route_plot_points, save_route_image


def _route():
    return Route(
        waypoints=[
            Waypoint(x=0.0, y=0.0, yaw=0.0),
            Waypoint(x=10.0, y=0.0, yaw=0.0),
            Waypoint(x=10.0, y=10.0, yaw=90.0),
        ]
    )


def test_route_plot_points_uses_gui_transform():
    xs, ys = route_plot_points(_route())
    # plot (x, y) = (y_carla, x_carla) — same transform as the GUI window
    assert list(xs) == [0.0, 0.0, 10.0]
    assert list(ys) == [0.0, 10.0, 10.0]


def test_save_route_image_writes_rgba_png(tmp_path):
    out = tmp_path / "route.png"
    save_route_image(_route(), str(out))
    data = out.read_bytes()
    assert data[:8] == b"\x89PNG\r\n\x1a\n"
    # IHDR payload: width (16:24), height, then bit depth and colour type
    assert data[24] == 8  # bit depth
    assert data[25] == 6  # colour type 6 = RGBA (transparent-capable)


def test_saved_image_contains_red_line_and_transparency(tmp_path):
    import matplotlib.pyplot as plt

    out = tmp_path / "route.png"
    save_route_image(_route(), str(out))
    img = plt.imread(str(out))
    assert img.shape[2] == 4  # RGBA
    r, g, b, a = img[..., 0], img[..., 1], img[..., 2], img[..., 3]
    # some pixels are (nearly) opaque red — the route line
    red_mask = (r > 0.8) & (g < 0.3) & (b < 0.3) & (a > 0.5)
    assert red_mask.any()
    # and most of the image is fully transparent (no map, no background)
    assert (a == 0).mean() > 0.5


def test_save_route_image_rejects_single_waypoint(tmp_path):
    route = Route(waypoints=[Waypoint(x=0.0, y=0.0, yaw=0.0)])
    with pytest.raises(ValueError):
        save_route_image(route, str(tmp_path / "x.png"))


def test_cli_flag_exists_and_defaults_false():
    args = build_argparser().parse_args(["map.xodr"])
    assert args.store_resulting_route_image is False
    args = build_argparser().parse_args(
        ["map.xodr", "--test-route", "r.xml", "--store-resulting-route-image"]
    )
    assert args.store_resulting_route_image is True
