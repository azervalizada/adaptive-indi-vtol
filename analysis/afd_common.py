"""Shared run function for AFD Steps 2 and 3 (3 Dec 2026)."""
import json
import sys
import numpy as np
sys.path.insert(0, ".")
from src.qp_params import QPParams
from src.qp_indi import QPGains
from src.qp_adaptive import QPRLSSettings
from src.qp_cdrls import QPRLSCDINDI, CDSettings
from src.qp_afd import QPAFDINDI
from src.qp_controllers import make_qp_plant, DT_CTRL
from src.qp_sim import simulate_qp
from src.qp_scenarios import QPScenario

ETA_MIN = QPRLSSettings().eta_min


def make(spec, thr):
    cd = CDSettings(threshold=thr, reset=spec.get("reset", True))
    if spec["kind"] == "rls_cd":
        c = QPRLSCDINDI(QPParams(), QPGains(), DT_CTRL, cd=cd)
    else:
        c = QPAFDINDI(QPParams(), QPGains(), DT_CTRL, b=spec.get("b", 1.0), a_yaw=spec.get("a_yaw", 0.0),
                      schedule=spec.get("schedule"), cd=cd)
    c._known.wind_mode = spec.get("wind_mode", "ground")
    c._known.vane_sigma_deg = spec.get("vane_sigma_deg", 1.0)
    c._known.vane_seed = spec.get("vane_seed", 77)
    return c


def job(args):
    from src.qp_scenarios import qp_metrics
    name, spec, sc, thr = args
    ctrl = make(spec, thr)
    row = {"controller": name, "V": sc.V, "seed": sc.seed,
           "rotor": None if sc.fault is None else sc.fault.rotor + 1,
           "eta": None if sc.fault is None else sc.fault.eta}
    try:
        res = simulate_qp(make_qp_plant(sc), ctrl, sc.V, t_end=sc.t_end, fault=sc.fault)
        row.update(qp_metrics(res, sc))
    except Exception as e:
        row.update({"error": repr(e), "lost": True})
        return row
    row["z_max"] = ctrl.z_max
    row["alarms"] = json.dumps([round(a, 3) for a in ctrl.alarms])
    if sc.fault is not None:
        t, eh = res["t"], res["eta_hat"]
        r = sc.fault.rotor
        target = max(sc.fault.eta, ETA_MIN)
        k = (t >= sc.t0 + 1.95) & (t < sc.t0 + 2.05)
        if k.any():
            row["err_2s"] = float(np.mean(np.abs(eh[k, r] - target)))
            row["identified"] = bool(row["err_2s"] <= 0.1 + 1e-3)
            # added after the first Step 2b run (3 Dec, 23:45), before looking at any of these values:
            # an identification only counts as isolation if the healthy rotors are not also pulled down
            healthy = [i for i in range(4) if i != r]
            row["min_healthy_2s"] = float(np.min(eh[k][:, healthy]))
            row["isolated"] = bool(row["identified"] and row["min_healthy_2s"] > 0.5)
        after = [a for a in ctrl.alarms if a >= sc.t0 - 1e-9]
        row["t_detect"] = (after[0] - sc.t0) if after else None
        bad = np.where((t >= sc.t0) & (np.abs(eh[:, r] - target) > 0.1 + 1e-3))[0]
        if not bad.size:
            row["t_ident"] = 0.0
        elif bad[-1] + 1 < len(t):
            row["t_ident"] = float(t[bad[-1] + 1] - sc.t0)
        else:
            row["t_ident"] = None
    return row


def calibrate(pool, specs, speeds):
    cal = [QPScenario("cal", V, seed=0) for V in speeds]
    rows = pool.map(job, [(n, s, c, np.inf) for n, s in specs.items() for c in cal])
    thr = {n: 1.5 * max(r["z_max"] for r in rows if r["controller"] == n and "z_max" in r) for n in specs}
    return thr, rows
