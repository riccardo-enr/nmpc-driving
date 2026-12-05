"""SpeedProfile and profile_reference (#13): holds, ramp accelerations, and a
horizon whose x is the integral of v."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from scenario_node import SpeedProfile, profile_reference  # noqa: E402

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
        pts = profile_reference(p, 5.0, s0, DT, N)
        assert len(pts) == N + 1 and pts[0].x == 5.0 + s0
        for a, b in zip(pts, pts[1:]):
            assert (b.x - a.x) / DT == pytest.approx(a.v)
            assert a.v == p(a.x - 5.0) and a.y == 0.0 and a.psi == 0.0


def test_bad_parameters():
    with pytest.raises(ValueError):
        SpeedProfile(v_high=6.0, v_low=10.0)
