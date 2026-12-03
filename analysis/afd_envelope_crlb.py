"""AFD Step 2a (3 Dec 2026): best-case identifiability map, extended from analysis/ns_capacity.py.

Two excitation families, both added to a steady flight condition at airspeed V:
  ns     : the two null-space directions of G(V) (attitude and thrust unchanged as far as the model
           knows), surfaces within b x 2 deg, rotors within b x 1.5 N, sines at 2.0 and 3.3 Hz;
  ns+yaw : the above plus the yaw-differential rotor pattern (null space of the roll, pitch and thrust
           rows only), i.e. the heading is allowed to oscillate. Its amplitude is set by a heading
           budget psi_max at 2.6 Hz (open-loop double integration of the yaw acceleration: a conservative
           estimate of the heading swing, the yaw loop would reduce it), capped at b x 1.5 N per rotor.
Same regression, noise and white-noise assumption as ns_capacity.py (CRLB = best case, a lower bound).
    python analysis/afd_envelope_crlb.py -> results/afd_envelope_crlb.csv, results/afd_envelope_crlb.txt
"""
import csv
import sys
import numpy as np
sys.path.insert(0, ".")
from src.qp_params import QPParams
from src.qp_indi import QPINDIController, QPGains
from src.qp_adaptive import QPRLSSettings
from analysis.ns_capacity import null_basis, crlb, DELTA_EXC, A_ROT, F1, F2, DT

F_YAW = 2.6
SPEEDS = range(0, 13)
BUDGETS = (0.25, 0.5, 1.0, 2.0)
PSI_MAX_DEG = (0.0, 1.0, 2.0, 5.0)


def yaw_pattern(G):
    """Rotor-only direction that leaves roll, pitch and thrust unchanged (unit max-abs)."""
    A = G[[0, 1, 3], 0:4]
    _, _, Vt = np.linalg.svd(A)
    n = np.zeros(6)
    n[0:4] = Vt[-1]
    return n / np.max(np.abs(n))


def scaled(n, b):
    lim = max(np.max(np.abs(n[4:6])) / (b * DELTA_EXC), np.max(np.abs(n[0:4])) / (b * A_ROT), 1e-300)
    return n / lim


def analyse(V, b, psi_deg, c, w):
    G = c.effectiveness(float(V))
    D = np.diag(c.u_max - c.u_min)
    N = null_basis(G, D)
    n1, n2 = scaled(N[:, 0], b), scaled(N[:, 1], b)
    ny = yaw_pattern(G)
    yaw_acc_per_N = abs(G[2] @ ny)                 # rad/s^2 per N of rotor amplitude
    om = 2 * np.pi * F_YAW
    a_y = 0.0
    if psi_deg > 0:
        a_y = min(np.radians(psi_deg) * om ** 2 / max(yaw_acc_per_N, 1e-12), b * A_ROT)
    t = np.arange(0, 2.0 + DT, DT)
    u = (np.outer(np.sin(2 * np.pi * F1 * t), n1) + np.outer(np.sin(2 * np.pi * F2 * t), n2)
         + np.outer(np.sin(om * t), a_y * ny))
    du = np.diff(u, axis=0)
    G_rot = G[:, 0:4]
    F = np.zeros((4, 4))
    for d in du:
        Phi = (G_rot * d[None, 0:4]) * w[:, None]
        F += Phi.T @ Phi
    psi_swing = np.degrees(a_y * yaw_acc_per_N / om ** 2)
    return {"V": V, "budget": b, "psi_budget_deg": psi_deg, "yaw_amp_N": a_y,
            "psi_swing_deg": psi_swing, "worst_crlb_2s": float(np.max(crlb(F))),
            "rotor_amp_max_N": float(np.max(np.abs(u[:, 0:4])))}


def main():
    p = QPParams()
    c = QPINDIController(p, QPGains(), DT)
    w = 1.0 / np.array(QPRLSSettings().row_noise)
    rows = [analyse(V, b, s, c, w) for s in PSI_MAX_DEG for b in BUDGETS for V in SPEEDS]
    keys = list(rows[0])
    with open("results/afd_envelope_crlb.csv", "w", newline="") as f:
        wr = csv.DictWriter(f, fieldnames=keys); wr.writeheader(); wr.writerows(rows)

    def first_V(s, b, lim=0.1):
        ok = [r["V"] for r in rows if r["psi_budget_deg"] == s and r["budget"] == b and r["worst_crlb_2s"] <= lim]
        return min(ok) if ok else None

    L = ["Best-case identifiability map (assumptions in analysis/afd_envelope_crlb.py)",
         "worst CRLB of eta after 2 s; 'ns' = attitude kept; 'psi' = heading allowed to swing", ""]
    for s in PSI_MAX_DEG:
        L.append(f"heading budget {s:g} deg" + (" (null space only)" if s == 0 else ""))
        L.append("   V  " + "".join(f"| b x{b:<5g}" for b in BUDGETS))
        for V in SPEEDS:
            cells = [next(r for r in rows if r["psi_budget_deg"] == s and r["budget"] == b and r["V"] == V)
                     for b in BUDGETS]
            L.append(f"  {V:2d}  " + "".join(f"| {r['worst_crlb_2s']:<7.3g}" for r in cells))
        L.append("  lowest V with CRLB <= 0.1: " + ", ".join(f"x{b:g}: {first_V(s, b)}" for b in BUDGETS))
        h = next(r for r in rows if r["psi_budget_deg"] == s and r["budget"] == 1.0 and r["V"] == 0)
        L.append(f"  hover, budget x1: yaw-pattern rotor amplitude {h['yaw_amp_N']:.3f} N, heading swing "
                 f"{h['psi_swing_deg']:.2f} deg (open-loop estimate)")
        L.append("")
    txt = "\n".join(L)
    print(txt)
    open("results/afd_envelope_crlb.txt", "w").write(txt + "\n")


if __name__ == "__main__":
    main()
