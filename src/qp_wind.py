"""Time-varying wind for the plant (AFD Step 5, 4 Dec 2026). The controllers never see it; they only
see their sensors (the airspeed sensor and the IMU feel it through the aircraft's motion).

WindField(t) = onset(t) * steady + sum of 1-cos gusts + turbulence.
- onset: the steady part rises smoothly from 0 between t = 1 and 3 s (the flight starts trimmed in calm air);
- gust: 1-cos in time, (t0, duration, amplitude vector NED);
- turbulence: per axis a first-order Gauss-Markov process (std sigma, correlation time tau), a simple
  stand-in for Dryden turbulence, not the Dryden spectra; vertical std = horizontal std / 2.
"""
from dataclasses import dataclass, field
import numpy as np


@dataclass
class WindField:
    steady: tuple = (0.0, 0.0, 0.0)
    gusts: tuple = ()                 # ((t0, duration, (n, e, d)), ...)
    sigma: float = 0.0                # horizontal turbulence std [m/s]
    tau: float = 1.0                  # correlation time [s]
    seed: int = 0
    onset: float = 1.0                # the steady part and the turbulence fade in over [onset, onset + 2] s
    t_end: float = 30.0
    dt: float = 0.001
    _turb: np.ndarray = field(default=None, repr=False)

    def __post_init__(self):
        if self.sigma > 0:
            rng = np.random.default_rng(10_000 + self.seed)
            n = int(self.t_end / self.dt) + 2
            a = np.exp(-self.dt / self.tau)
            s = np.array([1.0, 1.0, 0.5]) * self.sigma
            w = np.zeros((n, 3))
            w[0] = rng.normal(0, 1, 3) * s * 0.0
            noise = rng.normal(0, 1, (n, 3)) * s * np.sqrt(1 - a * a)
            for i in range(1, n):
                w[i] = a * w[i - 1] + noise[i]
            # fade in with the steady part so the trimmed start is calm
            self._turb = w

    def _onset(self, t):
        if t <= self.onset:
            return 0.0
        if t >= self.onset + 2.0:
            return 1.0
        x = (t - self.onset) / 2.0
        return 0.5 * (1 - np.cos(np.pi * x))

    def __call__(self, t):
        k = self._onset(t)
        w = k * np.asarray(self.steady, float)
        for t0, dur, amp in self.gusts:
            if t0 <= t <= t0 + dur:
                w = w + 0.5 * (1 - np.cos(2 * np.pi * (t - t0) / dur)) * np.asarray(amp, float)
        if self._turb is not None:
            i = min(int(t / self.dt), len(self._turb) - 1)
            w = w + k * self._turb[i]
        return w
