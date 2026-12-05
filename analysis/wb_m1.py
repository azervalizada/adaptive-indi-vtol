"""Wind-bias diagnosis M1 (5 Dec 2026): model mismatch vs feedback bias. Protocol: docs/wb_m1_protocol.md.
    python analysis/wb_m1.py  ->  results/wb_m1.csv, results/wb_m1.txt
"""
import csv
import json
import sys
from multiprocessing import Pool
import numpy as np
sys.path.insert(0, ".")
from analysis.afd_common import make, calibrate, ETA_MIN
from analysis.afd_step3 import Schedule, empirical_table
from analysis.afd_wind import wind_scenario, WIND_CASES, T_END
from src.qp_controllers import make_qp_plant
from src.qp_sim import simulate_qp

SPEEDS = (0.0, 4.0, 8.0, 12.0)
CAL_SPEEDS = (0.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0)
MODELS = ("ground", "pitot", "oracle")
F_CASES = ("steady_cross3", "steady_head3", "gust_lat2", "gust_lat4", "gust_up2", "turb_light_s1", "turb_light_s2")


def specs():
    sch = Schedule(empirical_table())
    sp = {}
    for m in MODELS:
        sp[f"rls/{m}"] = {"kind": "rls_cd", "reset": False, "wind_mode": m}
        sp[f"sched/{m}"] = {"kind": "afd", "schedule": sch, "reset": False, "wind_mode": m}
    return sp


def job(args):
    name, spec, sc, thr = args
    ctrl = make(spec, thr)
    row = {"variant": name, "V": sc.V, "wind_case": sc.wind_case}
    try:
        res = simulate_qp(make_qp_plant(sc), ctrl, sc.V, t_end=T_END, wind_fn=sc.wind_fn)
    except Exception as e:
        row.update({"error": repr(e), "lost": True})
        return row
    t, eh, tilt = res["t"], res["eta_hat"], res["tilt_err_deg"]
    k = t >= 3.0
    row["lost"] = res["diverged_at"] is not None or bool(np.any(tilt[k] > 90))
    dev = np.abs(eh[k] - 1.0)
    row["max_dev"] = float(dev.max())
    for i in range(4):
        row[f"max_dev_r{i + 1}"] = float(dev[:, i].max())
    row["mean_dev"] = float(dev.max(axis=1).mean())
    row["floor"] = bool(eh[k].min() <= ETA_MIN + 1e-3)
    row["healthy"] = bool(row["max_dev"] < 0.2 and not row["floor"] and not row["lost"])
    row["would_be_alarms"] = len([a for a in ctrl.alarms if a >= 3.0])
    row["tilt_rms_deg"] = float(np.sqrt(np.mean(tilt[k] ** 2)))
    row["z_max"] = ctrl.z_max
    return row


def main():
    sp = specs()
    pool = Pool()
    thr, _ = calibrate(pool, sp, CAL_SPEEDS)
    print("thresholds", thr, flush=True)
    scs = [wind_scenario("wb", V, c) for c in WIND_CASES for V in SPEEDS]
    rows = pool.map(job, [(n, sp[n], s, thr[n]) for s in scs for n in sp])
    keys = sorted({k for r in rows for k in r})
    with open("results/wb_m1.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(rows)
    json.dump(thr, open("results/wb_m1_thresholds.json", "w"))

    R = {(r["variant"], r["wind_case"], r["V"]): r for r in rows}
    names = list(sp)
    L = [f"Wind-bias M1 (docs/wb_m1_protocol.md); thresholds {thr}", "",
         "max |eta_hat - 1| after 3 s (* = touches the 0.1 floor), would-be alarms in brackets",
         "case          V   " + "".join(f"{n:>16s}" for n in names)]
    for c in WIND_CASES:
        for V in SPEEDS:
            cells = []
            for n in names:
                r = R[(n, c, V)]
                cells.append("LOST" if r["lost"] else f"{r['max_dev']:.2f}{'*' if r['floor'] else ' '}({r['would_be_alarms']})")
            L.append(f"{c:13s} {V:3.0f}  " + "".join(f"{x:>16s}" for x in cells))
        L.append("")
    F = [(c, V) for c in F_CASES for V in SPEEDS if not R[("rls/ground", c, V)]["healthy"]]
    ok_or = [k for k in F if R[("rls/oracle",) + k]["healthy"]]
    ok_pi = [k for k in ok_or if R[("rls/pitot",) + k]["healthy"]]
    d1 = len(ok_or) / len(F) if F else float("nan")
    d2 = len(ok_pi) / len(ok_or) if ok_or else float("nan")
    verdict1 = ("model mismatch dominates" if d1 >= 0.75 else "feedback bias (or other) dominates" if d1 <= 0.25
                else "both matter")
    allF = [(c, V) for c in F_CASES for V in SPEEDS]
    h = {n: sum(R[(n,) + k]["healthy"] for k in allF) for n in names}
    alarms = {n: sum(R[(n,) + k]["would_be_alarms"] for k in allF) for n in names}
    L += ["Decision rules:",
          f"  F = {len(F)} of {len(allF)} steady/gust/light-turbulence cases where rls/ground is not healthy",
          f"  (D1) rls/oracle healthy in {len(ok_or)}/{len(F)} = {d1:.0%} -> {verdict1}",
          f"  (D2) rls/pitot healthy in {len(ok_pi)}/{len(ok_or)} of those = {d2:.0%} -> "
          f"{'pitot correction enough' if d2 >= 0.75 else 'pitot correction not enough'}",
          f"  (D3) healthy over the {len(allF)} cases: " + ", ".join(f"{n} {h[n]}" for n in names),
          f"  (D4) would-be alarms over those cases: " + ", ".join(f"{n} {alarms[n]}" for n in names),
          f"  oracle fails (cases in F where even rls/oracle is not healthy): {[k for k in F if k not in ok_or]}"]
    txt = "\n".join(L)
    print(txt)
    open("results/wb_m1.txt", "w").write(txt + "\n")


if __name__ == "__main__":
    main()
