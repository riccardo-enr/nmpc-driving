"""step_steer.fit (#19) recovers cf, cr from exact steady states of the solver's model."""

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from step_steer import fit  # noqa: E402

M, LF, LR, CF, CR = 1782.0, 1.302, 1.368, 90000.0, 120000.0


def steady_state(vx, r):
    """(vx, vy, r, delta) with vy' = r' = 0 in generate_solver.py's bicycle model."""
    L = LF + LR
    alpha_r = M * vx * r * LF / (L * CR)
    vy = LR * r - vx * math.tan(alpha_r)  # alpha_r = -atan2(vy - lr r, vx)
    delta = 0.0
    for _ in range(50):  # Fyf depends on cos(delta): fixed point
        alpha_f = M * vx * r * LR / (L * math.cos(delta) * CF)
        delta = alpha_f + math.atan2(vy + LF * r, vx)
    return vx, vy, r, delta


def test_fit_recovers_stiffness():
    pts = [steady_state(v, a / v) for v in (6.0, 8.0, 10.0) for a in (1.5, 2.5, 3.5)]
    cf, cr, r2f, r2r = fit(pts, M, LF, LR)
    assert cf == pytest.approx(CF, rel=1e-6)
    assert cr == pytest.approx(CR, rel=1e-6)
    assert r2f == pytest.approx(1.0) and r2r == pytest.approx(1.0)
