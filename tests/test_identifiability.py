"""Checks for the identifiability analysis and the null-space-excitation prototype (3 Dec 2026)."""
import numpy as np
from src.qp_params import QPParams
from src.qp_indi import QPINDIController, QPGains
from src.qp_adaptive import QPRLSSettings
from src.qp_nsrls import QPNSRLSINDI
from analysis.ns_capacity import analyse, null_basis

DT = 0.002


def test_post_alloc_hook_is_identity_for_the_main_controllers():
    c = QPINDIController(QPParams(), QPGains(), DT)
    u = np.arange(6.0)
    assert np.array_equal(c.post_alloc(u, c.effectiveness(8.0)), u)


def test_excitation_lies_in_the_null_space_of_the_estimated_G():
    c = QPNSRLSINDI(QPParams(), QPGains(), DT)
    c.eta_hat = np.array([0.4, 1.0, 1.0, 1.0])
    G = c.effectiveness(8.0)
    u0 = np.array([10.0, 10.0, 10.0, 10.0, 0.0, 0.0])       # far from every limit
    for _ in range(50):
        du = c.post_alloc(u0, G) - u0
        assert np.linalg.norm(G @ du) < 1e-9 * max(1.0, np.linalg.norm(du))
    assert np.max(np.abs(du[4:6])) <= 2 * np.radians(2.0) + 1e-12


def test_a_rotor_estimated_at_zero_is_excited():
    c = QPNSRLSINDI(QPParams(), QPGains(), DT)
    c.eta_hat = np.array([0.0, 1.0, 1.0, 1.0])
    G = c.effectiveness(8.0)
    u0 = np.array([10.0, 10.0, 10.0, 10.0, 0.0, 0.0])
    amp = max(abs((c.post_alloc(u0, G) - u0)[0]) for _ in range(500))
    assert amp > 0.5                                         # N


def test_nsrls_differs_from_rls_only_in_the_dead_zone():
    a, b = QPRLSSettings(), QPNSRLSINDI(QPParams(), QPGains(), DT).s
    assert b.threshold == 0.0
    for k in ("lag", "forget", "p0", "p_max", "eta_min", "eta_max", "row_noise", "aero_model"):
        assert getattr(a, k) == getattr(b, k)


def test_no_rotor_excitation_in_hover_and_bound_falls_with_speed():
    c = QPINDIController(QPParams(), QPGains(), DT)
    w = 1.0 / np.array(QPRLSSettings().row_noise)
    D = np.diag(c.u_max - c.u_min)
    N = null_basis(c.effectiveness(0.0), D)
    assert np.allclose(N[0:4], 0.0, atol=1e-9)              # hover: null space = surfaces only
    worst = [analyse(V, 1.0, c, w)["crlb_2s"].max() for V in (2, 4, 8, 12)]
    assert all(x > y for x, y in zip(worst, worst[1:]))
    assert worst[1] <= 0.1 < worst[0]                       # 4 m/s is the first even speed below 0.1
