"""lane_node (#12): camera ground projection and the centreline fit on a mask
rendered from a known Route (straight 10 m, then the curve scenario's left arc)."""

import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from lane_node import Camera, LanePath, centre_points, fit_path
from scenario_node import LANE_LINE, LANE_WIDTH, Route

CAM = Camera(0.3, 1.3, 0.1745, 1.5708, 320, 180)  # launch values, half resolution


def test_round_trip_and_axes():
    u, v = np.meshgrid(np.arange(0, 320, 7), np.arange(100, 180, 5))
    g = CAM.ground(u, v)
    pu, pv = CAM.pixel(g[..., 0], g[..., 1])
    assert np.allclose(pu, u) and np.allclose(pv, v)
    assert np.isnan(CAM.ground(160, 0)).all()  # above the horizon
    ((x, y),) = CAM.ground([CAM.cu], [179])
    x_bottom = 0.3 + 1.3 / math.tan(0.1745 + math.atan(CAM.cv / CAM.f))
    assert y == pytest.approx(0.0) and x == pytest.approx(x_bottom)
    assert CAM.pixel(10.0, 2.0)[0] < CAM.cu  # left of the car -> left of the image


def render(route: Route):
    """Boolean mask: pixels whose ground point lies on one of the two lane lines."""
    v, u = np.mgrid[0 : CAM.height, 0 : CAM.width]
    g = CAM.ground(u, v)
    mask = np.zeros(u.shape, bool)
    for i, j in zip(*np.nonzero(~np.isnan(g[..., 0]) & (g[..., 0] < 40.0))):
        lat = route.project(*g[i, j])[1]
        mask[i, j] = abs(abs(lat) - LANE_WIDTH / 2) < LANE_LINE / 2
    return mask


@pytest.mark.parametrize("radius", [math.inf, 25.5])
def test_fit_follows_route(radius):
    route = Route(0.0) if math.isinf(radius) else Route(0.0, 10.0, radius, math.pi / 2)
    pts = centre_points(render(route), CAM, LANE_WIDTH)
    assert len(pts) > 20
    assert (
        max(abs(route.project(*p)[1]) for p in pts) < 0.1
    )  # midpoints on the centre line
    path = fit_path(pts, 30.0)
    seen = path[(path[:, 0] >= 5.0) & (path[:, 0] <= pts[:, 0].max())]
    assert max(abs(route.project(*p)[1]) for p in seen) < 0.2
    lp = LanePath(path)
    assert lp.s[-1] >= 30.0 - 0.5
    s, lat = lp.project(0.0, 0.0)
    assert abs(lat) < 0.1 and s == pytest.approx(3.0, abs=0.1)  # path starts 3 m behind
