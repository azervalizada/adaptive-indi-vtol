"""Rotor-fault identifiability of the quadplane against airspeed (3 Dec 2026, A+ feasibility Part 1,
extended for the paper the same day).

Question: if the allocation adds excitation that the model says has no effect (null space of the
4 x 6 matrix G(V): 4 lift rotors, aileron, elevator; the pusher is allocated separately and is not
part of G), how precisely could each rotor's effectiveness eta_i be estimated?

Assumptions (all stated in the paper):
  * effectors: 4 lift rotors (0..24.5 N) and two surfaces (+-25 deg); excitation budget: surfaces
    within +-2 deg, rotors within +-1.5 N (x0.5 and x2 reported as well);
  * the two null-space directions, each scaled to the budget, driven by sines at 2.0 and 3.3 Hz;
  * regression of today's RLS: one-step increments at 500 Hz, y = G_rot diag(du) eta, rows weighted by
    the increment noise measured in fault-free flight (QPRLSSettings.row_noise);
  * noise treated as white from step to step. The filtered signals are in fact correlated, so the
    Cramer-Rao standard deviations below are a lower bound (best case), not a prediction;
  * the nominal G (no fault, no model error); excitation for 1 s and 2 s.
    python analysis/ns_capacity.py  ->  results/ns_capacity.txt, results/ns_capacity.csv
"""
import csv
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
SPEEDS = range(0, 13)
BUDGETS = (0.5, 1.0, 2.0)


def null_basis(G, D):
    """Canonical (basis-invariant) null-space basis, see src/qp_nsrls.canonical_null (review 3, C3b)."""
    from src.qp_nsrls import canonical_null
    return canonical_null(G, D)


def scaled(n, b):
    lim = max(np.max(np.abs(n[4:6])) / (b * DELTA_EXC), np.max(np.abs(n[0:4])) / (b * A_ROT))
    return n / lim


def crlb(F):
    if np.linalg.matrix_rank(F, tol=1e-12 * max(np.trace(F), 1e-300)) < 4:
        return np.full(4, np.inf)
    return np.sqrt(np.diag(np.linalg.inv(F)))


def analyse(V, b, c, w):
    G = c.effectiveness(float(V))
    D = np.diag(c.u_max - c.u_min)
    N = null_basis(G, D)
    n1, n2 = scaled(N[:, 0], b), scaled(N[:, 1], b)
    t = np.arange(0, 2.0 + DT, DT)
    u = np.outer(np.sin(2 * np.pi * F1 * t), n1) + np.outer(np.sin(2 * np.pi * F2 * t), n2)
    du = np.diff(u, axis=0)
    G_rot = G[:, 0:4]
    F = np.zeros((4, 4))
    out = {"V": V, "budget": b,
           "rotor_amp_N": np.max(np.abs(u[:, 0:4]), axis=0),
           "rotor_share_of_null": float(np.linalg.norm(N[0:4, :] / np.diag(D)[0:4, None]) /
                                        np.linalg.norm(N / np.diag(D)[:, None]))}
    for k, d in enumerate(du):
        Phi = (G_rot * d[None, 0:4]) * w[:, None]
        F += Phi.T @ Phi
        if abs((k + 1) * DT - 1.0) < DT / 2:
            out["crlb_1s"] = crlb(F)
    out["crlb_2s"] = crlb(F)
    return out


def main():
    c = QPINDIController(QPParams(), QPGains(), DT)
    w = 1.0 / np.array(QPRLSSettings().row_noise)
    rows = [analyse(V, b, c, w) for b in BUDGETS for V in SPEEDS]
    with open("results/ns_capacity.csv", "w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(["V", "budget", "rotor_share_of_null"] + [f"amp_r{i}" for i in range(1, 5)]
                    + [f"crlb1s_r{i}" for i in range(1, 5)] + [f"crlb2s_r{i}" for i in range(1, 5)])
        for r in rows:
            wr.writerow([r["V"], r["budget"], f"{r['rotor_share_of_null']:.4f}"]
                        + [f"{x:.4f}" for x in r["rotor_amp_N"]]
                        + [f"{x:.5f}" for x in r["crlb_1s"]] + [f"{x:.5f}" for x in r["crlb_2s"]])
    L = ["Rotor-fault identifiability by null-space excitation (assumptions in analysis/ns_capacity.py)",
         "Budget x1 = surfaces +-2 deg, rotors +-1.5 N. CRLB = Cramer-Rao standard deviation of eta",
         "(lower bound: noise treated as white). 'worst' = largest of the four rotors.", "",
         " V  | rotor share of null space | rotor amplitude [N] | worst CRLB 1 s | worst CRLB 2 s | "
         "worst CRLB 2 s, budget x0.5 / x2"]
    for V in SPEEDS:
        r1 = next(r for r in rows if r["V"] == V and r["budget"] == 1.0)
        rh = next(r for r in rows if r["V"] == V and r["budget"] == 0.5)
        r2 = next(r for r in rows if r["V"] == V and r["budget"] == 2.0)
        L.append(f"{V:3d} | {r1['rotor_share_of_null']:6.3f} | {np.round(r1['rotor_amp_N'], 2)} | "
                 f"{r1['crlb_1s'].max():8.3f} | {r1['crlb_2s'].max():8.3f} | "
                 f"{rh['crlb_2s'].max():.3f} / {r2['crlb_2s'].max():.3f}")
    for thr in (0.1, 0.05):
        for key in ("crlb_1s", "crlb_2s"):
            first = next((r["V"] for r in rows if r["budget"] == 1.0 and r[key].max() <= thr), None)
            L.append(f"lowest V with worst {key} <= {thr}: {first} m/s")
    txt = "\n".join(L)
    print(txt)
    open("results/ns_capacity.txt", "w").write(txt + "\n")


if __name__ == "__main__":
    main()
