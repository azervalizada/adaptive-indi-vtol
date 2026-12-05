"""Review 3, C3a (5 Dec 2026): the Cramer-Rao bound with the measured noise spectrum instead of white noise.

1. Fault-free flight (calm air, plant seed 0, 60 s) at V = 0..12 m/s with the tuned RLS regression but no
   dead-zone, so that every 2 ms row is formed; the residual e = y - Phi * 1 (true eta = 1) of each of the
   four weighted rows is logged after 2 s.
2. Welch PSD per row; ratio r_row(f) = (white level of the same variance) / PSD(f) at the excitation
   frequencies 2.0 and 3.3 Hz.
3. Fisher information as in ns_capacity.py (budget 1, 2 s), but each excitation direction's contribution
   weighted per row by r_row(its frequency): F = sum_j sum_k Phi_jk' diag(r(f_j)) Phi_jk. The white-noise
   value is recomputed in the same way (r = 1, cross terms between the two sines dropped) for comparison.
    python analysis/crlb_spectrum.py -> results/crlb_spectrum.txt
"""
import sys
from multiprocessing import Pool
import numpy as np
from scipy.signal import welch
sys.path.insert(0, ".")
from src.qp_params import QPParams
from src.qp_indi import QPGains, QPINDIController
from src.qp_adaptive import QPRLSINDI, QPRLSSettings
from src.qp_controllers import make_qp_plant, DT_CTRL
from src.qp_sim import simulate_qp
from src.qp_scenarios import QPScenario
from analysis.ns_capacity import null_basis, scaled, crlb, F1, F2, DT

SPEEDS = (0.0, 2.0, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0)
T_SIM = 60.0


def residuals(V):
    s = QPRLSSettings()
    s.threshold = 0.0
    c = QPRLSINDI(QPParams(), QPGains(), DT_CTRL, s)
    log = []
    orig = c.regression

    def reg(*a):
        row = orig(*a)
        if row is not None:
            y, Phi = row
            log.append(y - Phi @ np.ones(4))
        return row
    c.regression = reg
    simulate_qp(make_qp_plant(QPScenario("psd", V)), c, V, t_end=T_SIM)
    e = np.array(log)
    return V, e[int(2.0 / DT_CTRL):]


def ratios(e):
    fs = 1.0 / DT_CTRL
    f, S = welch(e, fs=fs, nperseg=2048, axis=0)
    white = e.var(axis=0) / (fs / 2.0)
    r = {}
    for fx in (F1, F2):
        i = np.argmin(np.abs(f - fx))
        r[fx] = white / S[i]
    return r


def fisher(V, r, c, w):
    G = c.effectiveness(float(V))
    D = np.diag(c.u_max - c.u_min)
    N = null_basis(G, D)
    t = np.arange(0, 2.0 + DT, DT)
    Fw, Fc = np.zeros((4, 4)), np.zeros((4, 4))
    for j, fx in enumerate((F1, F2)):
        n = scaled(N[:, j], 1.0)
        du = np.diff(np.outer(np.sin(2 * np.pi * fx * t), n), axis=0)
        for d in du:
            Phi = (G[:, 0:4] * d[None, 0:4]) * w[:, None]
            Fw += Phi.T @ Phi
            Fc += Phi.T @ np.diag(r[fx]) @ Phi
    return np.max(crlb(Fw)), np.max(crlb(Fc))


def main():
    with Pool() as pool:
        res = pool.map(residuals, SPEEDS)
    c = QPINDIController(QPParams(), QPGains(), DT)
    w = 1.0 / np.array(QPRLSSettings().row_noise)
    L = ["CRLB with the measured residual spectrum (analysis/crlb_spectrum.py); worst rotor after 2 s, budget 1",
         "PSD / white level at 2.0 Hz and 3.3 Hz per row (roll, pitch, yaw, thrust); bound white vs measured", ""]
    for V, e in res:
        r = ratios(e)
        bw, bc = fisher(V, r, c, w)
        L.append(f"V {V:4.0f}: PSD/white 2.0 Hz {np.round(1 / r[F1], 3).tolist()}, 3.3 Hz {np.round(1 / r[F2], 3).tolist()}; "
                 f"bound white {bw:.3g}, measured spectrum {bc:.3g}, ratio {bw / bc if np.isfinite(bc) else np.nan:.2f}")
    txt = "\n".join(L)
    print(txt)
    open("results/crlb_spectrum.txt", "w").write(txt + "\n")


if __name__ == "__main__":
    main()
