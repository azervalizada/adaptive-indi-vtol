"""A+ feasibility, Part 1 (3 Dec 2026): how much rotor excitation fits in the null space of the
quadplane allocation matrix G(V), and how well could RLS identify each rotor's eta with it?

For each airspeed V:
  * null space of G(V) scaled by the actuator ranges (6 actuators, 4 objectives -> dimension 2);
  * each basis vector scaled so that the surfaces stay within +-DELTA_EXC and the rotors within
    +-A_ROT (the excitation budget of docs/feasibility_A_plus.md);
  * the two scaled vectors driven by sines at F1 and F2; one-step increments at the RLS rate (500 Hz,
    lag 1), weighted by the measured increment noise (QPRLSSettings.row_noise);
  * Fisher information for eta (y = G_rot diag(du) eta) accumulated over 1 s, and the Cramer-Rao
    standard deviation of each eta after 1 s and 2 s;
  * the fraction of steps whose rotor increment passes today's RLS dead-zone (0.05 N).
    python analysis/ns_capacity.py  ->  results/ns_capacity.txt
"""
import sys
import numpy as np
sys.path.insert(0, ".")
from src.qp_params import QPParams
from src.qp_indi import QPINDIController, QPGains
from src.qp_adaptive import QPRLSSettings

DELTA_EXC = np.radians(2.0)
A_ROT = 1.5
F1, F2 = 2.0, 3.3
DT = 0.002


def null_basis(G, D):
    _, s, Vt = np.linalg.svd(G @ D)
    return D @ Vt[4:].T, s                       # 6 x 2 in physical units, singular values


def scaled(n):
    lim = max(np.max(np.abs(n[4:6])) / DELTA_EXC, np.max(np.abs(n[0:4])) / A_ROT)
    return n / lim


def main():
    p = QPParams()
    c = QPINDIController(p, QPGains(), DT)
    s = QPRLSSettings()
    w = 1.0 / np.array(s.row_noise)
    D = np.diag(c.u_max - c.u_min)
    t = np.arange(0, 2.0, DT)
    L = ["Null-space rotor excitation budget: surfaces +-2 deg, rotors +-1.5 N, sines 2.0 / 3.3 Hz",
         "V [m/s] | sv_min/sv_max | rotor amplitude per rotor [N] (vec1 ; vec2) | dead-zone pass | "
         "CRLB std of eta after 1 s / 2 s (rotors 1-4)", ""]
    for V in range(0, 13, 2):
        G = c.effectiveness(float(V))
        N, sv = null_basis(G, D)
        n1, n2 = scaled(N[:, 0]), scaled(N[:, 1])
        u = np.outer(np.sin(2 * np.pi * F1 * t), n1) + np.outer(np.sin(2 * np.pi * F2 * t), n2)
        du = np.diff(u, axis=0)
        G_rot = G[:, 0:4]
        F = np.zeros((4, 4))
        F1s = None
        for k, d in enumerate(du):
            Phi = (G_rot * d[None, 0:4]) * w[:, None]
            F += Phi.T @ Phi
            if F1s is None and (k + 1) * DT >= 1.0:
                F1s = F.copy()
        pass_frac = np.mean(np.linalg.norm(du[:, 0:4], axis=1) >= s.threshold)
        def crlb(Fm):
            try:
                return np.sqrt(np.diag(np.linalg.inv(Fm)))
            except np.linalg.LinAlgError:
                return np.full(4, np.inf)
        c1, c2 = crlb(F1s), crlb(F)
        L.append(f"{V:5d}   | {sv[-1] / sv[0]:.1e} | {np.round(n1[0:4], 2)} ; {np.round(n2[0:4], 2)} | "
                 f"{pass_frac:4.2f} | {np.round(c1, 3)} / {np.round(c2, 3)}")
    txt = "\n".join(L)
    print(txt)
    open("results/ns_capacity.txt", "w").write(txt + "\n")


if __name__ == "__main__":
    main()
