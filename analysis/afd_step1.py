"""AFD Step 1 (3 Dec 2026): RLS / NS-RLS with change detection + covariance reset.
Protocol and criteria: docs/afd_step1_estimator.md (fixed before any run).
    python analysis/afd_step1.py  ->  results/afd_step1.csv, results/afd_step1.txt
"""
import csv
import json
import sys
from multiprocessing import Pool
import numpy as np
sys.path.insert(0, ".")
from src.qp_params import QPParams
from src.qp_indi import QPGains
from src.qp_cdrls import QPRLSCDINDI, QPNSRLSCDINDI, CDSettings
from src.qp_controllers import make_qp_plant, DT_CTRL
from src.qp_sim import simulate_qp
from src.qp_scenarios import QPScenario, Fault, qp_metrics

SPEEDS = (0.0, 4.0, 8.0, 12.0)
ROTORS = (0, 1)
ETAS = (0.6, 0.3, 0.0)
NAMES = ("rls_cd", "nsrls_cd")
CLS = {"rls_cd": QPRLSCDINDI, "nsrls_cd": QPNSRLSCDINDI}


def job(args):
    name, sc, thr = args
    ctrl = CLS[name](QPParams(), QPGains(), DT_CTRL, cd=CDSettings(threshold=thr))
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
        k = (t >= sc.t0 + 1.95) & (t < sc.t0 + 2.05)
        if k.any():
            row["err_faulty_2s"] = float(np.mean(np.abs(eh[k, r] - sc.fault.eta)))
            row["min_healthy_2s"] = float(np.min(eh[k][:, [i for i in range(4) if i != r]]))
        after = [a for a in ctrl.alarms if a >= sc.t0 - 1e-9]
        row["t_detect"] = (after[0] - sc.t0) if after else None
        row["alarms_before_fault"] = len([a for a in ctrl.alarms if a < sc.t0 - 1e-9])
        # time until the estimate first stays within 0.1 (to the end of the run)
        bad = np.where((t >= sc.t0) & (np.abs(eh[:, r] - sc.fault.eta) > 0.1))[0]
        row["t_ident"] = (float(t[bad[-1] + 1] - sc.t0) if bad.size and bad[-1] + 1 < len(t)
                          else (0.0 if not bad.size else None))
    return row


def main():
    pool = Pool()
    cal = [QPScenario("cal", V, seed=0) for V in SPEEDS]
    rows_cal = pool.map(job, [(n, s, np.inf) for n in NAMES for s in cal])
    thr = {n: 1.5 * max(r["z_max"] for r in rows_cal if r["controller"] == n) for n in NAMES}
    print("thresholds", thr, flush=True)
    scs = [QPScenario("afd1", V, Fault(r, e, 5.0)) for V in SPEEDS for r in ROTORS for e in ETAS]
    scs += [QPScenario("val", V, seed=1) for V in SPEEDS]
    rows = pool.map(job, [(n, s, thr[n]) for s in scs for n in NAMES])
    for r in rows_cal:
        r["seed"] = 0
    allrows = rows_cal + rows
    keys = sorted({k for r in allrows for k in r})
    with open("results/afd_step1.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(allrows)
    json.dump(thr, open("results/afd_step1_thresholds.json", "w"))

    base = list(csv.DictReader(open("results/ns_feasibility.csv")))
    L = ["AFD Step 1 (criteria: docs/afd_step1_estimator.md)", f"thresholds: {thr}", ""]
    for n in ("rls", "nsrls") + NAMES:
        L.append(n)
        for V in SPEEDS:
            if n in NAMES:
                fr = [r for r in rows if r["controller"] == n and r["V"] == V and r.get("rotor")]
                ok = [r for r in fr if not r["lost"]]
                ff = [r for r in rows if r["controller"] == n and r["V"] == V and not r.get("rotor")]
                err = [r["err_faulty_2s"] for r in ok if r.get("err_faulty_2s") is not None]
                pk = [r["tilt_peak_deg"] for r in ok]
                sat = [r.get("rotor_sat_frac", 0) + r.get("surf_sat_frac", 0) for r in ok]
                det = [r for r in fr if r.get("t_detect") is not None and r["t_detect"] <= 0.2]
                fa = sum(len(json.loads(r["alarms"])) for r in ff if "alarms" in r)
                rf = ff[0].get("tilt_rms_deg", np.nan) if ff and not ff[0]["lost"] else np.nan
                tid = [r["t_ident"] for r in ok if r.get("t_ident") is not None]
                extra = (f", detected<=0.2s {len(det)}/{len(fr)}, false alarms (seed 1) {fa}, "
                         f"median t_ident {np.median(tid) if tid else np.nan:.2f} s ({len(tid)} reach)")
            else:
                fr = [r for r in base if r["controller"] == n and float(r["V"]) == V and r["rotor"]]
                ok = [r for r in fr if r["lost"] == "False"]
                ff = [r for r in base if r["controller"] == n and float(r["V"]) == V and not r["rotor"]]
                err = [float(r["err_faulty_2s"]) for r in ok if r["err_faulty_2s"]]
                pk = [float(r["tilt_peak_deg"]) for r in ok]
                sat = [float(r.get("rotor_sat_frac") or 0) + float(r.get("surf_sat_frac") or 0) for r in ok]
                rf = float(ff[0]["tilt_rms_deg"]) if ff and ff[0]["lost"] == "False" else np.nan
                extra = ""
            ident = sum(e <= 0.1 for e in err)
            L.append(f"  V {V:4.0f}: lost {len(fr) - len(ok)}/{len(fr)}, identified {ident}/{len(ok)}, "
                     f"mean err {np.mean(err) if err else np.nan:.3f}, peak tilt {np.mean(pk) if pk else np.nan:.2f} deg, "
                     f"ff RMS tilt {rf:.3f} deg, sat {np.mean(sat) if sat else np.nan:.3f}{extra}")
        L.append("")
    txt = "\n".join(L)
    print(txt)
    open("results/afd_step1.txt", "w").write(txt + "\n")


if __name__ == "__main__":
    main()
