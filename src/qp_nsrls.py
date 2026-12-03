"""A+ feasibility prototype (3 Dec 2026): RLS-INDI with excitation in the null space of the estimated
allocation matrix ("NS-RLS"). Generic null-space excitation in the spirit of Li, Myschik, Holzapfel
(JGCD 2023) and Park et al. (AST 2026); not a reproduction of either. Settings fixed in
docs/feasibility_A_plus.md before any simulation.

After the WLS allocation, a two-sine signal is added along the null space of the estimated G (with
the current eta_hat): the surfaces stay within +-2 deg, the rotors within +-1.5 N. Because it lies in
the null space of the model, it does not change the commanded moments and thrust as far as the model
knows; a rotor whose estimate is wrong produces a mismatch that INDI corrects and RLS learns from.
A rotor whose estimate sits at 0 has a zero column and therefore lies entirely in the null space,
so it keeps being excited.
"""
from dataclasses import dataclass, field
import numpy as np
from .qp_adaptive import QPRLSINDI, QPRLSSettings


@dataclass
class NSExcitation:
    delta_exc: float = np.radians(2.0)
    a_rot: float = 1.5
    f1: float = 2.0
    f2: float = 3.3


class QPNSRLSINDI(QPRLSINDI):
    def __init__(self, params_nominal, gains, dt, settings=None, exc=None):
        s = settings or QPRLSSettings()
        s.threshold = 0.0                       # the one documented change (no dead-zone)
        super().__init__(params_nominal, gains, dt, s)
        self.exc = exc or NSExcitation()
        self._D = np.diag(self.u_max - self.u_min)
        self._N_prev = None
        self._t = 0.0

    def _null(self, G):
        _, _, Vt = np.linalg.svd(G @ self._D)
        N = self._D @ Vt[4:].T                  # 6 x 2, physical units
        N /= np.linalg.norm(N, axis=0, keepdims=True)
        if self._N_prev is not None:            # keep the basis continuous (SVD signs/rotations jump)
            U, _, Wt = np.linalg.svd(N.T @ self._N_prev)
            N = N @ (U @ Wt)
        self._N_prev = N
        return N

    def post_alloc(self, u, G):
        self._t += self.dt
        e = self.exc
        N = self._null(G)
        out = np.zeros(6)
        for j, f in enumerate((e.f1, e.f2)):
            n = N[:, j]
            lim = max(np.max(np.abs(n[4:6])) / e.delta_exc, np.max(np.abs(n[0:4])) / e.a_rot, 1e-12)
            out += (n / lim) * np.sin(2 * np.pi * f * self._t)
        return np.clip(u + out, self.u_min, self.u_max)
