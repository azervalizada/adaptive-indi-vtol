"""AFD Step 7 (4 Dec 2026): rotor faults during the forward transition, with the airspeed schedule.
Protocol: docs/afd_step7_transition.md.
    python analysis/afd_transition.py  ->  results/afd_step7.csv, results/afd_step7.txt
"""
import csv
import json
import sys
from multiprocessing import Pool
import numpy as np
sys.path.insert(0, ".")
from analysis.afd_common import make, ETA_MIN
from analysis.afd_ramp import specs
from src.qp_controllers import make_qp_plant
from src.qp_sim import simulate_qp
from src.tr_scenarios import TRScenario, transition_reference, tr_metrics

ACCEL = 2.0
FAULT_SPEEDS = (0.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0)
ROTORS = (0, 1)
ETAS = (0.3, 0.0)
RAMPS = (0.0, 4.0)


def tr_job(args):
    name, spec, sc, thr = args
    ctrl = make(spec, thr)
    row = {"controller": name, "accel": sc.accel, "V_f": sc.V_f, "rotor": None if sc.fault is None else sc.rotor + 1,
           "eta": None if sc.fault is None else sc.eta, "ramp": sc.ramp}
    try:
        res = simulate_qp(make_qp_plant(sc), ctrl, 0.0, t_end=sc.t_end, fault=sc.fault,
                          reference=transition_reference(sc.accel))
        row.update(tr_metrics(res, sc))
    except Exception as e:
        row.update({"error": repr(e), "lost": True, "completed": False})
        return row
    t, eh = res["t"], res["eta_hat"]
    row["alarms"] = json.dumps([round(a, 3) for a in ctrl.alarms])
    if sc.fault is None:
        k = t >= 3.0
        row["n_alarms"] = len([a for a in ctrl.alarms if a >= 3.0])
        row["max_dev"] = float(np.max(np.abs(eh[k] - 1.0)))
        return row
    f = sc.fault
    t_full = f.t0 + f.ramp
    after = [a for a in ctrl.alarms if a >= f.t0 - 1e-9]
    row["alarms_before"] = len([a for a in ctrl.alarms if 3.0 <= a < f.t0 - 1e-9])
    row["detected"] = bool(after)
    row["lat_onset"] = (after[0] - f.t0) if after else None
    k = (t >= t_full + 1.95) & (t < t_full + 2.05)
    r = f.rotor
    target = max(f.eta, ETA_MIN)
    row["err_raw"] = float(np.mean(np.abs(eh[k, r] - f.eta)))
    row["err_floor"] = float(np.mean(np.abs(eh[k, r] - target)))
    row["min_healthy"] = float(np.min(eh[k][:, [i for i in range(4) if i != r]]))
    row["isolated"] = bool(row["err_floor"] <= 0.1 + 1e-3 and row["min_healthy"] > 0.5)
    return row


def main():
    sp = specs()
    thr = json.load(open("results/afd_step4_thresholds.json"))
    sp["rls_paper"], thr["rls_paper"] = {"kind": "rls_cd"}, float("inf")
    names = ["rls_paper", "rls_cd", "afd_b1", "sched_empirical"]
    scs = [TRScenario("afd7", ACCEL)]
    scs += [TRScenario("afd7", ACCEL, Vf, r, e, ramp=T) for T in RAMPS for e in ETAS for Vf in FAULT_SPEEDS for r in ROTORS]
    rows = Pool().map(tr_job, [(n, sp[n], s, thr[n]) for s in scs for n in names])
    keys = sorted({k for r in rows for k in r})
    with open("results/afd_step7.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(rows)
    L = [f"AFD Step 7: faults during the transition, accel {ACCEL} m/s2 (docs/afd_step7_transition.md)", "",
         "nominal transition (no fault): alarms after 3 s | max |eta_hat - 1|"]
    for n in names:
        r = next(r for r in rows if r["controller"] == n and r["V_f"] is None)
        L.append(f"  {n:16s} " + ("LOST" if r["lost"] else f"{r['n_alarms']} | {r['max_dev']:.3f}"))
    L += ["", "per fault speed V_f (8 faults each: rotor 1/2 x eta 0.3/0 x abrupt/ramp 4 s):",
          "  controller        V_f: completed / lost / detected / isolated"]
    tot = {}
    for n in names:
        cells = []
        for Vf in FAULT_SPEEDS:
            fr = [r for r in rows if r["controller"] == n and r["V_f"] == Vf]
            c = (sum(bool(r.get("completed")) for r in fr), sum(bool(r["lost"]) for r in fr),
                 sum(bool(r.get("detected")) for r in fr if not r["lost"]),
                 sum(bool(r.get("isolated")) for r in fr if not r["lost"]))
            cells.append(f"{Vf:g}: {c[0]}/{c[1]}/{c[2]}/{c[3]}")
        fr = [r for r in rows if r["controller"] == n and r["V_f"] is not None]
        tot[n] = (sum(bool(r.get("completed")) for r in fr), sum(bool(r["lost"]) for r in fr),
                  sum(bool(r.get("isolated")) for r in fr if not r["lost"]), len(fr))
        L.append(f"  {n:16s} " + "  ".join(cells))
    L += ["", "totals (completed, lost, isolated, of):"] + [f"  {n:16s} {tot[n]}" for n in names]
    nom = next(r for r in rows if r["controller"] == "sched_empirical" and r["V_f"] is None)
    t1 = (not nom["lost"]) and nom["n_alarms"] == 0 and nom["max_dev"] < 0.2
    L += ["", "Criteria (sched_empirical):",
          f"  (T1) nominal transition without alarm, estimates within 0.2: {'pass' if t1 else 'FAIL'}",
          f"  (T2) completed >= rls_paper ({tot['sched_empirical'][0]} vs {tot['rls_paper'][0]}): "
          f"{'pass' if tot['sched_empirical'][0] >= tot['rls_paper'][0] else 'FAIL'}",
          f"  (T3) isolated > rls_paper ({tot['sched_empirical'][2]} vs {tot['rls_paper'][2]}): "
          f"{'pass' if tot['sched_empirical'][2] > tot['rls_paper'][2] else 'FAIL'}"]
    txt = "\n".join(L)
    print(txt)
    open("results/afd_step7.txt", "w").write(txt + "\n")


if __name__ == "__main__":
    main()
