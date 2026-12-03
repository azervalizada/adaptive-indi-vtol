"""Diagnostic for Step 5 (4 Dec 2026, after the run): which regression rows drift in wind (paper RLS, no detector).
Output was printed to the console and copied into docs/afd_step5_wind.md."""
import sys; sys.path.insert(0, ".")
import numpy as np
from multiprocessing import Pool
from analysis.afd_wind import wind_scenario, T_END
from src.qp_cdrls import QPRLSCDINDI, CDSettings
from src.qp_params import QPParams; from src.qp_indi import QPGains
from src.qp_controllers import make_qp_plant, DT_CTRL
from src.qp_sim import simulate_qp

def run(a):
    case, V, rows = a
    c = QPRLSCDINDI(QPParams(), QPGains(), DT_CTRL, cd=CDSettings(threshold=np.inf))
    m = np.zeros(4); m[list(rows)] = 1.0
    c._w = c._w * m + 1e-12
    sc = wind_scenario("d", V, case)
    res = simulate_qp(make_qp_plant(sc), c, V, t_end=T_END, wind_fn=sc.wind_fn)
    k = res["t"] >= 3
    return case, V, rows, float(np.max(np.abs(res["eta_hat"][k] - 1)))

jobs = [(c, V, r) for c, V in (("gust_up2", 0.0), ("gust_up2", 8.0), ("gust_lat2", 8.0), ("turb_light_s1", 8.0), ("steady_cross3", 12.0))
        for r in ((0, 1, 2, 3), (0, 1, 2), (3,), (0, 1))]
for out in Pool().map(run, jobs):
    print(out)
