"""Checks added after review 3 (5 Dec 2026): basis-invariant null space, wind field, KnownPart wind modes,
no mutation of settings."""
import sys
import numpy as np
sys.path.insert(0, ".")
from src.qp_params import QPParams
from src.qp_indi import QPGains, QPINDIController
from src.qp_adaptive import QPRLSSettings
from src.qp_nsrls import canonical_null, QPNSRLSINDI
from src.qp_wind import WindField
from src.qp_controllers import DT_CTRL


def test_null_basis_independent_of_row_transform():
    c = QPINDIController(QPParams(), QPGains(), DT_CTRL)
    D = np.diag(c.u_max - c.u_min)
    rng = np.random.default_rng(1)
    for V in (0.0, 6.0, 12.0):
        G = c.effectiveness(V)
        T = rng.normal(size=(4, 4)) + 4 * np.eye(4)       # same null space, different SVD
        Q1, Q2 = canonical_null(G, D), canonical_null(T @ G, D)
        assert np.allclose(Q1, Q2, atol=1e-8)
        assert np.allclose(G @ Q1, 0, atol=1e-9)
        assert np.allclose(Q1.T @ Q1, np.eye(2), atol=1e-9)


def test_settings_not_mutated():
    s = QPRLSSettings()
    th = s.threshold
    QPNSRLSINDI(QPParams(), QPGains(), DT_CTRL, s)
    assert s.threshold == th


def test_wind_field_onset_and_gust():
    w = WindField(steady=(0.0, 3.0, 0.0), gusts=((6.0, 1.0, (0.0, 2.0, 0.0)),))
    assert np.allclose(w(0.5), 0) and np.allclose(w(4.0), [0, 3, 0])
    assert np.isclose(w(6.5)[1], 5.0) and np.isclose(w(7.5)[1], 3.0)
    t = WindField(sigma=1.0, seed=3, t_end=200.0)
    x = np.array([t(tt) for tt in np.arange(10.0, 200.0, 0.05)])
    assert 0.7 < x[:, 0].std() < 1.3 and 0.35 < x[:, 2].std() < 0.65


def test_knownpart_wind_modes():
    from src.qp_adaptive import KnownPart
    from src.qp_cdrls import QPRLSCDINDI
    ctrl = QPRLSCDINDI(QPParams(), QPGains(), DT_CTRL)
    ctrl.delta_hat = np.zeros(2)
    base = {"q": np.array([1.0, 0, 0, 0]), "gyro": np.zeros(3), "vel": np.array([10.0, 0, 0]),
            "airspeed": 10.0, "T_push": 0.0}
    out = {}
    for mode, wind in (("ground", 0.0), ("oracle", 0.0), ("ground", 3.0), ("oracle", 3.0)):
        k = KnownPart(ctrl, aero_model=True, wind_mode=mode)
        o, _ = k.update(dict(base, wind_true=np.array([0.0, wind, 0.0])))
        out[(mode, wind)] = o
    assert np.allclose(out[("ground", 0.0)], out[("oracle", 0.0)])
    assert np.allclose(out[("ground", 3.0)], out[("ground", 0.0)])      # ground mode ignores the wind
    assert not np.allclose(out[("oracle", 3.0)], out[("ground", 3.0)])  # sideslip changes the aerodynamics
