"""Checks for the AFD additions (3 Dec 2026)."""
import sys
import numpy as np
sys.path.insert(0, ".")
from src.qp_params import QPParams
from src.qp_indi import QPGains
from src.qp_adaptive import QPRLSINDI
from src.qp_cdrls import QPRLSCDINDI, CDSettings
from src.qp_afd import QPAFDINDI
from src.qp_controllers import DT_CTRL


def _rows(seed=0, n=200):
    rng = np.random.default_rng(seed)
    G = QPRLSINDI(QPParams(), QPGains(), DT_CTRL)._G_rot
    for _ in range(n):
        du = rng.normal(0, 0.3, 4)
        Phi = G * du[None, :] / 0.01             # weighted rows, as in regression(): unit noise
        yield Phi @ np.array([1.0, 0.5, 1.0, 1.0]) + rng.normal(0, 1.0, 4), Phi


def test_infinite_threshold_is_plain_rls():
    a = QPRLSINDI(QPParams(), QPGains(), DT_CTRL)
    b = QPRLSCDINDI(QPParams(), QPGains(), DT_CTRL, cd=CDSettings(threshold=np.inf))
    for c in (a, b):
        rows = iter(_rows())
        c.regression = lambda *args, rows=rows: next(rows)
        for _ in range(200):
            c.observe(None, None, None, None)
    assert np.allclose(a.eta_hat, b.eta_hat) and np.allclose(a.P, b.P)
    assert b.alarms == []


def test_alarm_resets_covariance():
    c = QPRLSCDINDI(QPParams(), QPGains(), DT_CTRL, cd=CDSettings(threshold=50.0))
    c.P = 1e-8 * np.eye(4)                       # wound down
    rows = iter(_rows())                         # truth eta_2 = 0.5, estimate 1: large innovations
    c.regression = lambda *args: next(rows)
    for _ in range(200):
        c.observe(None, None, None, None)
    assert c.alarms, "the mismatch must raise an alarm"
    assert abs(c.eta_hat[1] - 0.5) < 0.05


def test_yaw_pattern_only_moves_heading():
    c = QPAFDINDI(QPParams(), QPGains(), DT_CTRL, b=0.0, a_yaw=1.5)
    for V in (0.0, 6.0, 12.0):
        G = c.effectiveness(V)
        n = c._yaw_pattern(G)
        assert np.allclose(G[[0, 1, 3], 0:4] @ n, 0, atol=1e-9)
        assert abs(G[2, 0:4] @ n) > 0


def test_schedule_takes_next_lower_speed():
    from analysis.afd_step3 import Schedule
    s = Schedule({0: (1.0, 1.5), 4: (2.0, 0.0), 8: (0.5, 0.0)})
    assert s(3.9) == (1.0, 1.5) and s(4.0) == (2.0, 0.0) and s(11.0) == (0.5, 0.0)
