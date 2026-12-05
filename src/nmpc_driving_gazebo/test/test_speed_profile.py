"""SpeedProfile, Route, CurveAwareProfile and profile_reference (#13, #14, #15): holds, ramp
accelerations, route geometry, and a horizon whose arc length is the integral of v."""

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from scenario_node import CurveAwareProfile, Route, SpeedProfile, profile_reference  # noqa: E402

DT, N = 0.05, 40


def test_holds_and_breakpoints():
    p = SpeedProfile()  # 10 -> 6 -> 10, +1.5 / -2.0 m/s^2, 40 m holds
    assert p.s_low == pytest.approx(56.0)
    assert p.s_rise == pytest.approx(96.0)
    assert p.s_high == pytest.approx(96.0 + 64.0 / 3.0)
    assert p(0.0) == p(39.9) == 10.0
    assert p(56.0) == p(95.9) == 6.0
    assert p(p.s_high) == p(500.0) == 10.0


def test_ramp_acceleration():
    p = SpeedProfile()
    ds = 1e-4
    for s, a in [(48.0, -2.0), (106.0, 1.5)]:  # dv/dt = v dv/ds
        assert p(s) * (p(s + ds) - p(s - ds)) / (2 * ds) == pytest.approx(a, rel=1e-3)


def test_reference_is_consistent():
    p = SpeedProfile()
    for s0 in [0.0, 30.0, 50.0, 90.0, 110.0, 200.0]:
        pts = profile_reference(p, Route(5.0), s0, DT, N)
        assert len(pts) == N + 1 and pts[0].x == 5.0 + s0
        for a, b in zip(pts, pts[1:]):
            assert (b.x - a.x) / DT == pytest.approx(a.v)
            assert a.v == p(a.x - 5.0) and a.y == 0.0 and a.psi == 0.0


def test_bad_parameters():
    with pytest.raises(ValueError):
        SpeedProfile(v_high=6.0, v_low=10.0)


def test_route_geometry():
    """Route (#14): pose/project round trip, continuous pose and yaw at both
    joints, lateral sign (left > 0)."""
    p = SpeedProfile()
    r = Route(2.0, p.s_low, (p.s_rise - p.s_low) / (math.pi / 2), math.pi / 2)
    assert r.radius == pytest.approx(80.0 / math.pi)
    assert r.pose(r.s_exit) == pytest.approx((2.0 + p.s_low + r.radius, r.radius, math.pi / 2))
    for s in [0.0, 30.0, 56.0, 70.0, 96.0, 140.0]:
        x, y, psi = r.pose(s)
        assert r.project(x, y) == pytest.approx((s, 0.0), abs=1e-9)
        # 0.3 m to the left of the route
        assert r.project(x - 0.3 * math.sin(psi), y + 0.3 * math.cos(psi)) == pytest.approx((s, 0.3), abs=1e-9)
    for joint in [r.l1, r.s_exit]:
        a, b = r.pose(joint - 1e-6), r.pose(joint + 1e-6)
        assert b == pytest.approx(a, abs=1e-5)


def test_curve_reference():
    p = SpeedProfile()
    r = Route(0.0, p.s_low, (p.s_rise - p.s_low) / (math.pi / 2), math.pi / 2)
    for s0 in [40.0, 50.0, 90.0, 100.0]:
        pts = profile_reference(p, r, s0, DT, N)
        for a, b in zip(pts, pts[1:]):
            # chord <= arc = v dt, and yaw turns at most v dt / R per sample
            assert math.hypot(b.x - a.x, b.y - a.y) == pytest.approx(a.v * DT, rel=1e-3)
            assert abs(b.psi - a.psi) <= a.v * DT / r.radius + 1e-12


def test_curve_aware_profile():
    """CurveAwareProfile (#15): cap sqrt(a_lat R) on the arc, brake/accel ramps
    at the set limits ending at the arc joints, v_high far from the bend."""
    p = SpeedProfile()
    r = Route(0.0, p.s_low, (p.s_rise - p.s_low) / (math.pi / 2), math.pi / 2)
    c = CurveAwareProfile(r, v_high=10.0, a_lat=2.0, accel=1.5, brake=2.0)
    assert c.v_low == pytest.approx(math.sqrt(2.0 * 80.0 / math.pi))
    for s in [r.l1, 70.0, r.s_exit]:
        assert c(s) == pytest.approx(c.v_low) and c(s) ** 2 / r.radius <= 2.0 + 1e-9
    assert c(0.0) == c(c.s_brake - 1e-6) == c(500.0) == 10.0
    ds = 1e-4
    for s, a in [((c.s_brake + r.l1) / 2, -2.0), (r.s_exit + 5.0, 1.5)]:
        assert c(s) * (c(s + ds) - c(s - ds)) / (2 * ds) == pytest.approx(a, rel=1e-3)
    with pytest.raises(ValueError):
        CurveAwareProfile(r, a_lat=5.0)  # sqrt(5 R) > 10 m/s: nothing to brake for


def test_right_bend_mirrors_left():
    left, right = Route(1.0, 10.0, 20.0, math.pi / 2), Route(1.0, 10.0, 20.0, -math.pi / 2)
    assert right.s_exit == left.s_exit
    for s in [-5.0, 0.0, 12.0, 25.0, 10.0 + 10.0 * math.pi, 60.0]:
        (lx, ly, lp), (rx, ry, rp) = left.pose(s), right.pose(s)
        assert (rx, ry, rp) == pytest.approx((lx, -ly, -lp))
    for x, y in [(5.0, 0.3), (25.0, 8.0), (30.0, 15.0), (32.0, 40.0)]:
        (ls, ll), (rs, rl) = left.project(x, y), right.project(x, -y)
        assert rs == pytest.approx(ls) and rl == pytest.approx(-ll)
