"""Model facts quoted in Section 2 (review 3, minor 12; 5 Dec 2026).
    python analysis/model_facts.py -> results/model_facts.txt
Rotor roll authority: rolling moment when the two right rotors lose and the two left rotors gain the same thrust
dT while total thrust stays at the weight, dT = min(T_hover, T_max - T_hover). Aileron roll authority:
q S b C_l_delta_a delta_max at airspeed V. Wing share of the weight: 1 - (sum of rotor thrusts in level trim) / (m g).
"""
import sys
import numpy as np
sys.path.insert(0, ".")
from src.qp_params import QPParams
from src.quadplane import Quadplane

p = QPParams()
W = p.mass * p.g
Th = W / 4
dT = min(Th, p.T_max - Th)
L_rot = 4 * abs(p.rotor_xy[0, 1]) * dT
L = [f"hover thrust per rotor {Th:.2f} N, T_max {p.T_max} N, dT {dT:.2f} N",
     f"rotor roll authority {L_rot:.1f} Nm"]
cross = None
for V in np.arange(1.0, 20.01, 0.5):
    La = 0.5 * p.rho * V ** 2 * p.S * p.b * abs(p.C_ell_delta_a) * p.delta_max
    if cross is None and La >= L_rot:
        cross = V
L.append(f"aileron roll authority equals the rotors' at {cross} m/s")
pl = Quadplane(p)
for V in (8.0, 12.0, 15.0):
    x, u = pl.trim(V)
    L.append(f"level trim at {V:g} m/s: rotor thrust {np.sum(u[0:4]):.1f} N of weight {W:.1f} N, wing share {1 - np.sum(u[0:4]) / W:.0%}")
txt = "\n".join(L)
print(txt)
open("results/model_facts.txt", "w").write(txt + "\n")
