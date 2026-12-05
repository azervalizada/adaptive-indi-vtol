"""Diagnostic for M1b (5 Dec 2026, after the run): air-data lag versus noise. Printed output copied into docs/wb_m1_protocol.md."""
import sys; sys.path.insert(0, ".")
import numpy as np
from multiprocessing import Pool
from analysis.afd_common import make
from analysis.afd_wind import wind_scenario, T_END
from src.qp_controllers import make_qp_plant
from src.qp_sim import simulate_qp
def run(a):
    case, V, tp, tv, sg, pn = a
    c = make({"kind": "rls_cd", "reset": False, "wind_mode": "airdata", "vane_sigma_deg": sg}, np.inf)
    c._known.PITOT_TAU, c._known.VANE_TAU = max(tp, 1e-9), max(tv, 1e-9)
    sc = wind_scenario("d", V, case)
    pl = make_qp_plant(sc); pl.airspeed_noise_std = pn
    res = simulate_qp(pl, c, V, t_end=T_END, wind_fn=sc.wind_fn)
    k = res["t"] >= 3
    eh = res["eta_hat"][k]
    return case, V, tp, tv, sg, pn, round(float(np.max(np.abs(eh - 1))), 3), np.round(eh.min(0), 2).tolist(), np.round(eh.max(0), 2).tolist()
J = [(c, V, tp, tv, sg, pn) for c, V in (("turb_light_s1", 8.0), ("gust_up2", 8.0), ("steady_cross3", 12.0))
     for tp, tv, sg, pn in ((0, 0, 0, 0.0), (0, 0, 0, 0.2), (0.1, 0, 0, 0.0), (0, 0.02, 0, 0.0), (0, 0, 0.5, 0.0))]
for o in Pool().map(run, J): print(o)
