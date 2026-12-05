"""AFD Step 1 (3 Dec 2026): RLS with a change detector and covariance reset. Settings fixed in
docs/afd_step1_estimator.md before any simulation.

The detector watches the normalised innovation squared (NIS) of the RLS regression rows; when its
50 ms exponential mean exceeds a threshold (calibrated on fault-free flight) the covariance is reset to
its initial value p0 I, so the estimator can learn again after a fault instead of staying as certain as
it was before it (covariance wind-down).
"""
from dataclasses import dataclass
import numpy as np
from .qp_adaptive import QPRLSINDI, QPRLSSettings
from .qp_nsrls import QPNSRLSINDI


@dataclass
class CDSettings:
    tau: float = 0.05          # time constant of the NIS mean [s]
    threshold: float = np.inf  # set from calibration (docs/afd_step1_estimator.md)
    hold: float = 0.5          # no new alarm for this long after one [s]
    reset: bool = True         # False: monitor only (alarms recorded, covariance untouched)


class _ChangeDetect:
    def _cd_init(self, cd):
        self.cd = cd or CDSettings()
        self.z = 0.0
        self.z_max = 0.0       # largest z after warm-up (calibration)
        self.alarms = []       # times of alarms [s]
        self._t_cd = 0.0
        self._hold_until = -1.0

    def observe(self, u_f, wdot_f, acc_f, meas):
        self._t_cd += self.dt
        row = self.regression(u_f, wdot_f, acc_f, meas)
        if row is None:
            return
        y, Phi = row
        P = self.P
        S = Phi @ P @ Phi.T + np.eye(4)
        e = y - Phi @ self.eta_hat
        nis = float(e @ np.linalg.solve(S, e))
        a = min(1.0, self.dt / self.cd.tau)
        self.z = (1 - a) * self.z + a * nis
        if self._t_cd >= self._hold_until:
            self.z_max = max(self.z_max, self.z)
            if self.z > self.cd.threshold:
                self.alarms.append(self._t_cd)
                if self.cd.reset:
                    self.P = self.s.p0 * np.eye(4)
                    P = self.P
                    S = Phi @ P @ Phi.T + np.eye(4)
                self.z = 0.0
                self._hold_until = self._t_cd + self.cd.hold
        K = P @ Phi.T @ np.linalg.inv(S)
        self.eta_hat = np.clip(self.eta_hat + K @ e, self.s.eta_min, self.s.eta_max)
        P = (P - K @ Phi @ P) / self.s.forget
        np.fill_diagonal(P, np.minimum(np.diag(P), self.s.p_max))
        self.P = 0.5 * (P + P.T)


class QPRLSCDINDI(_ChangeDetect, QPRLSINDI):
    def __init__(self, params_nominal, gains, dt, settings=None, cd=None):
        QPRLSINDI.__init__(self, params_nominal, gains, dt, settings)
        self._cd_init(cd)


class QPNSRLSCDINDI(_ChangeDetect, QPNSRLSINDI):
    def __init__(self, params_nominal, gains, dt, settings=None, exc=None, cd=None):
        QPNSRLSINDI.__init__(self, params_nominal, gains, dt, settings, exc)
        self._cd_init(cd)
