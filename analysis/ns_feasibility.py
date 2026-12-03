"""A+ feasibility, Part 2 (3 Dec 2026): today's RLS vs null-space-excitation RLS (NS-RLS), each with
eta_min = 0.1 and 0. Scenarios and go/no-go criteria: docs/feasibility_A_plus.md (fixed beforehand).
    python analysis/ns_feasibility.py  ->  results/ns_feasibility.csv, results/ns_feasibility.txt
"""
import csv
import sys
from multiprocessing import Pool
import numpy as np
sys.path.insert(0, ".")
from src.qp_params import QPParams
from src.qp_indi import QPGains
from src.qp_adaptive import QPRLSINDI, QPRLSSettings
from src.qp_nsrls import QPNSRLSINDI
from src.qp_controllers import make_qp_plant, DT_CTRL
from src.qp_sim import simulate_qp
from src.qp_scenarios import QPScenario, Fault, qp_metrics

SPEEDS = (0.0, 4.0, 8.0, 12.0)
ROTORS = (0, 1)
ETAS = (0.6, 0.3, 0.0)


def make(name):
    s = QPRLSSettings()
    if name.endswith("eta0"):
        s.eta_min = 0.0
    cls = QPNSRLSINDI if name.startswith("ns") else QPRLSINDI
    return cls(QPParams(), QPGains(), DT_CTRL, s)


NAMES = ("rls", "rls_eta0", "nsrls", "nsrls_eta0")


def job(args):
    name, sc = args
    try:
        plant = make_qp_plant(sc)
        res = simulate_qp(plant, make(name), sc.V, t_end=sc.t_end, fault=sc.fault)
        m = qp_metrics(res, sc)
        row = {"controller": name, "V": sc.V, "rotor": None if sc.fault is None else sc.fault.rotor + 1,
               "eta": None if sc.fault is None else sc.fault.eta, **m}
        if sc.fault is not None and "eta_hat" in res:
            t, eh = res["t"], res["eta_hat"]
            k = (t >= sc.t0 + 1.95) & (t < sc.t0 + 2.05)
            r = sc.fault.rotor
            if k.any():
                row["err_faulty_2s"] = float(np.mean(np.abs(eh[k, r] - sc.fault.eta)))
                healthy = [i for i in range(4) if i != r]
                row["min_healthy_2s"] = float(np.min(eh[k][:, healthy]))
        return row
    except Exception as e:
        return {"controller": name, "V": sc.V, "error": repr(e), "lost": True}


def main():
    scs = [QPScenario("feas", V, Fault(r, e, 5.0)) for V in SPEEDS for r in ROTORS for e in ETAS]
    scs += [QPScenario("feas", V) for V in SPEEDS]
    rows = Pool().map(job, [(n, s) for s in scs for n in NAMES])
    keys = sorted({k for r in rows for k in r})
    with open("results/ns_feasibility.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(rows)
    L = ["A+ feasibility (criteria in docs/feasibility_A_plus.md)", ""]
    for n in NAMES:
        L.append(n)
        for V in SPEEDS:
            fr = [r for r in rows if r["controller"] == n and r["V"] == V and r.get("rotor")]
            ff = [r for r in rows if r["controller"] == n and r["V"] == V and not r.get("rotor")]
            ok = [r for r in fr if not r["lost"]]
            ident = [r for r in ok if r.get("err_faulty_2s") is not None and r["err_faulty_2s"] <= 0.1]
            lock = [r for r in ok if r.get("min_healthy_2s") is not None and r["min_healthy_2s"] <= 0.5]
            err = np.mean([r["err_faulty_2s"] for r in ok if r.get("err_faulty_2s") is not None] or [np.nan])
            pk = np.mean([r["tilt_peak_deg"] for r in ok] or [np.nan])
            rf = ff[0].get("tilt_rms_deg", np.nan) if ff and not ff[0]["lost"] else np.nan
            sat = np.mean([r.get("rotor_sat_frac", 0) + r.get("surf_sat_frac", 0) for r in ok] or [np.nan])
            L.append(f"  V {V:4.0f}: lost {len(fr) - len(ok)}/{len(fr)}, identified(<=0.1 at 2 s) {len(ident)}/{len(ok)}, "
                     f"mean err {err:.3f}, healthy<=0.5 {len(lock)}, peak tilt {pk:.2f} deg, "
                     f"fault-free RMS tilt {rf:.3f} deg, sat {sat:.3f}")
        L.append("")
    txt = "\n".join(L)
    print(txt)
    open("results/ns_feasibility.txt", "w").write(txt + "\n")


if __name__ == "__main__":
    main()
