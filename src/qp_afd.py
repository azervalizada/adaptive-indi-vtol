"""AFD Step 2-3 (3 Dec 2026): excitation variants on top of NS-RLS with change detection.

- scale b: null-space excitation amplitudes b x (2 deg, 1.5 N), as in analysis/afd_envelope_crlb.py;
- yaw pattern: in addition, the rotor pattern that leaves roll, pitch and thrust unchanged (only the
  heading is disturbed), at 2.6 Hz, rotor amplitude a_yaw [N]. This is the only excitation that reaches
  the rotors in hover;
- schedule: optional function V -> (b, a_yaw) evaluated on the measured airspeed (Step 3).
"""
import numpy as np
from .qp_adaptive import QPRLSSettings
from .qp_cdrls import QPNSRLSCDINDI, CDSettings
from .qp_nsrls import NSExcitation

F_YAW = 2.6


class QPAFDINDI(QPNSRLSCDINDI):
    def __init__(self, params_nominal, gains, dt, settings=None, b=1.0, a_yaw=0.0, schedule=None, cd=None):
        e0 = NSExcitation()
        super().__init__(params_nominal, gains, dt, settings, NSExcitation(e0.delta_exc, e0.a_rot), cd)
        self._e0 = e0
        self.b, self.a_yaw, self.schedule = b, a_yaw, schedule
        self._Va = 0.0
        self._ny_prev = None

    def update(self, meas, ref):
        self._Va = meas["airspeed"]
        return super().update(meas, ref)

    def _yaw_pattern(self, G):
        _, _, Vt = np.linalg.svd(G[[0, 1, 3], 0:4])
        n = Vt[-1] / np.max(np.abs(Vt[-1]))
        if self._ny_prev is not None and n @ self._ny_prev < 0:
            n = -n
        elif self._ny_prev is None and n[np.flatnonzero(np.abs(n) > 1e-3 * np.max(np.abs(n)))[0]] < 0:
            n = -n                                                     # canonical sign (review 3, C3b)
        self._ny_prev = n
        return n

    def post_alloc(self, u, G):
        b, a_yaw = self.schedule(self._Va) if self.schedule is not None else (self.b, self.a_yaw)
        self.exc.delta_exc = b * self._e0.delta_exc
        self.exc.a_rot = b * self._e0.a_rot
        # no excitation at all: behave like the tuned RLS (dead-zone back on), as rls_cd
        self.s.threshold = QPRLSSettings().threshold if (b == 0 and a_yaw == 0) else 0.0
        if b > 0:
            u = super().post_alloc(u, G)        # advances the time and adds the null-space part
        else:
            self._t += self.dt
        if a_yaw > 0:
            out = np.zeros(6)
            out[0:4] = a_yaw * self._yaw_pattern(G) * np.sin(2 * np.pi * F_YAW * self._t)
            u = np.clip(u + out, self.u_min, self.u_max)
        return u
