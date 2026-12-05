"""AFD Step 4 (4 Dec 2026): ramp faults, no wind. Protocol: docs/afd_step4_ramp.md.
    python analysis/afd_ramp.py  ->  results/afd_step4.csv, results/afd_step4.txt
Also used by Step 6 (ramp + wind) through run_set().
"""
import csv
import json
import sys
from multiprocessing import Pool
import numpy as np
sys.path.insert(0, ".")
from analysis.afd_common import make, calibrate, ETA_MIN
from analysis.afd_step3 import Schedule, empirical_table
from src.qp_controllers import make_qp_plant
from src.qp_sim import simulate_qp
from src.qp_scenarios import QPScenario, Fault, qp_metrics

SPEEDS = (0.0, 4.0, 8.0, 12.0)
CAL_SPEEDS = (0.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0)
ROTORS = (0, 1)
ETAS = (0.3, 0.0)
RAMPS = (0.0, 0.5, 1.0, 2.0, 4.0, 10.0)


def specs():
    return {"rls_cd": {"kind": "rls_cd"},
            "afd_b1": {"kind": "afd", "b": 1.0},
            "sched_empirical": {"kind": "afd", "schedule": Schedule(empirical_table())}}


def ramp_job(args):
    name, spec, sc, thr = args
    ctrl = make(spec, thr)
    f = sc.fault
    row = {"controller": name, "V": sc.V, "seed": sc.seed, "rotor": f.rotor + 1, "eta": f.eta,
           "ramp": f.ramp, "wind": json.dumps(getattr(sc, "wind", None)), "label": sc.name}
    try:
        res = simulate_qp(make_qp_plant(sc), ctrl, sc.V, t_end=sc.t_end, fault=f,
                          **({"wind_fn": sc.wind_fn} if getattr(sc, "wind_fn", None) else {}))
        row.update(qp_metrics(res, sc))
    except Exception as e:
        row.update({"error": repr(e), "lost": True})
        return row
    t, eh = res["t"], res["eta_hat"]
    r = f.rotor
    t_full = f.t0 + f.ramp
    t08 = f.t0 + f.ramp * 0.2 / (1.0 - f.eta) if f.ramp > 0 else f.t0       # eta(t) = 0.8
    after = [a for a in ctrl.alarms if a >= f.t0 - 1e-9]
    row["alarms"] = json.dumps([round(a, 3) for a in ctrl.alarms])
    row["alarms_before"] = len([a for a in ctrl.alarms if a < f.t0 - 1e-9])
    row["detected"] = bool(after)
    row["lat_onset"] = (after[0] - f.t0) if after else None
    row["lat_08"] = (after[0] - t08) if after else None
    k = (t >= t_full + 1.95) & (t < t_full + 2.05)
    target = max(f.eta, ETA_MIN)
    row["err_raw"] = float(np.mean(np.abs(eh[k, r] - f.eta)))
    row["err_floor"] = float(np.mean(np.abs(eh[k, r] - target)))
    row["at_floor"] = bool(np.mean(eh[k, r]) <= ETA_MIN + 1e-3)
    row["min_healthy"] = float(np.min(eh[k][:, [i for i in range(4) if i != r]]))
    row["isolated"] = bool(row["err_floor"] <= 0.1 + 1e-3 and row["min_healthy"] > 0.5)
    bad = np.where((t >= t_full) & (np.abs(eh[:, r] - target) > 0.1 + 1e-3))[0]
    row["t_ident_after_full"] = (0.0 if not bad.size else
                                 (float(t[bad[-1] + 1] - t_full) if bad[-1] + 1 < len(t) else None))
    return row


def run_set(pool, sp, scs, thr):
    return pool.map(ramp_job, [(n, sp[n], s, thr[n]) for s in scs for n in sp])


def summarise(rows, names, title, group=("ramp",)):
    L = [title, ""]
    for n in names:
        L.append(n)
        keys = sorted({tuple(r[g] for g in group) for r in rows if r["controller"] == n})
        for key in keys:
            for V in sorted({r["V"] for r in rows}):
                fr = [r for r in rows if r["controller"] == n and r["V"] == V and tuple(r[g] for g in group) == key]
                if not fr:
                    continue
                ok = [r for r in fr if not r["lost"]]
                det = [r for r in ok if r.get("detected")]
                l08 = [r["lat_08"] for r in det if r.get("lat_08") is not None]
                iso = [r for r in ok if r.get("isolated")]
                floor = [r for r in ok if r["eta"] == 0.0 and r.get("at_floor")]
                eta0 = [r for r in ok if r["eta"] == 0.0]
                er = [r["err_raw"] for r in ok if r["eta"] > 0 and "err_raw" in r]
                pk = [r["tilt_peak_deg"] for r in ok]
                L.append(f"  {'/'.join(str(x) for x in key):>12s} V {V:4.0f}: lost {len(fr) - len(ok)}/{len(fr)}, "
                         f"recovered {sum(bool(r.get('recovered')) for r in ok)}, detected {len(det)}/{len(ok)} "
                         f"(median latency from eta=0.8: {np.median(l08) if l08 else np.nan:+.3f} s), "
                         f"isolated {len(iso)}/{len(ok)}, eta=0 at floor {len(floor)}/{len(eta0)}, "
                         f"raw err (eta 0.3) {np.mean(er) if er else np.nan:.3f}, "
                         f"peak tilt {np.mean(pk) if pk else np.nan:.2f} deg")
        L.append("")
    return "\n".join(L)


def main():
    sp = specs()
    pool = Pool()
    thr, rows_cal = calibrate(pool, sp, CAL_SPEEDS)
    print("thresholds", thr, flush=True)
    json.dump(thr, open("results/afd_step4_thresholds.json", "w"))
    scs = [QPScenario("ramp", V, Fault(r, e, 5.0, ramp=T)) for T in RAMPS for V in SPEEDS for r in ROTORS for e in ETAS]
    rows = run_set(pool, sp, scs, thr)
    keys = sorted({k for r in rows for k in r})
    with open("results/afd_step4.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(rows)
    txt = summarise(rows, list(sp), f"AFD Step 4: ramp faults, no wind (docs/afd_step4_ramp.md); thresholds {thr}")
    # criteria for sched_empirical
    s = [r for r in rows if r["controller"] == "sched_empirical"]
    L = [txt, "Criteria (sched_empirical):"]
    r1 = []
    for T in RAMPS[1:]:
        ok = [r for r in s if r["ramp"] == T and not r["lost"]]
        r1.append((T, sum(bool(r["detected"]) for r in ok), len(ok)))
    L.append("  (R1) detected per T: " + ", ".join(f"T {T:g}: {d}/{n}" for T, d, n in r1)
             + ("  -> pass" if all(d >= 0.9 * n for _, d, n in r1) else "  -> FAIL"))
    hi = lambda T: sum(bool(r["isolated"]) for r in s if r["ramp"] == T and r["V"] >= 8 and not r["lost"])
    r2 = [(T, hi(T)) for T in RAMPS]
    L.append("  (R2) isolated at V >= 8 per T: " + ", ".join(f"T {T:g}: {k}" for T, k in r2)
             + ("  -> pass" if all(k >= r2[0][1] - 1 for _, k in r2[1:]) else "  -> FAIL"))
    lost = {n: sum(bool(r["lost"]) for r in rows if r["controller"] == n) for n in sp}
    L.append(f"  (R3) lost: {lost}" + ("  -> pass" if lost["sched_empirical"] <= lost["rls_cd"] else "  -> FAIL"))
    txt = "\n".join(L)
    print(txt)
    open("results/afd_step4.txt", "w").write(txt + "\n")


if __name__ == "__main__":
    main()
