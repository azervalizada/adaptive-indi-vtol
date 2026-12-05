"""Wind-bias M2 (5 Dec 2026, review 3): wind after convergence. Protocol: docs/wb_m2_protocol.md.
    python analysis/wb_m2.py  ->  results/wb_m2.csv, results/wb_m2.txt
"""
import csv
import json
import sys
from dataclasses import replace
from multiprocessing import Pool
import numpy as np
sys.path.insert(0, ".")
from analysis.afd_common import make, calibrate, ETA_MIN
from analysis.afd_step3 import Schedule, empirical_table
from analysis.afd_wind import WScenario, WIND_CASES
from src.qp_controllers import make_qp_plant
from src.qp_sim import simulate_qp
from src.qp_scenarios import AERO_KEYS
from src.qp_wind import WindField

SPEEDS = (0.0, 4.0, 8.0, 12.0)
CAL_SPEEDS = (0.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0)
T_END, ONSET, T_REF = 15.0, 5.0, 4.95
CASES = list(WIND_CASES)
F_CASES = ("steady_cross3", "steady_head3", "gust_lat2", "gust_lat4", "gust_up2", "turb_light_s1", "turb_light_s2")


def wind_kwargs(case):
    kw = dict(WIND_CASES[case])
    if "gusts" in kw:                                   # gusts at 9 s instead of 6 s
        kw["gusts"] = tuple((9.0, d, a) for _, d, a in kw["gusts"])
    return kw


def scenario(V, case, coef=False):
    i = CASES.index(case)
    sc = WScenario(f"wb2_{case}", V, None, wind_case=case,
                   wind_fn=WindField(onset=ONSET, t_end=T_END + 1.0, **wind_kwargs(case)))
    if coef:
        rng = np.random.default_rng(500 + i)
        sc = replace(sc, aero_scale=tuple((k, float(rng.uniform(0.7, 1.3))) for k in AERO_KEYS))
    return sc


def specs():
    sch = Schedule(empirical_table())
    sp = {f"rls/{m}": {"kind": "rls_cd", "reset": False, "wind_mode": m} for m in ("ground", "pitot", "oracle")}
    for s in (0.5, 1.0, 2.0):
        sp[f"rls/airdata{s:g}"] = {"kind": "rls_cd", "reset": False, "wind_mode": "airdata", "vane_sigma_deg": s}
    sp["rls/oracle_coef30"] = {"kind": "rls_cd", "reset": False, "wind_mode": "oracle", "coef": True}
    sp["sched/ground"] = {"kind": "afd", "schedule": sch, "reset": False, "wind_mode": "ground"}
    sp["sched/oracle"] = {"kind": "afd", "schedule": sch, "reset": False, "wind_mode": "oracle"}
    sp["sched_reset/oracle"] = {"kind": "afd", "schedule": sch, "reset": True, "wind_mode": "oracle"}
    return sp


def job(args):
    name, spec, V, case, thr = args
    spec = dict(spec, vane_seed=1000 + CASES.index(case))
    ctrl = make(spec, thr)
    sc = scenario(V, case, coef=spec.get("coef", False))
    row = {"variant": name, "V": V, "wind_case": case}
    try:
        res = simulate_qp(make_qp_plant(sc), ctrl, V, t_end=T_END, wind_fn=sc.wind_fn)
    except Exception as e:
        row.update({"error": repr(e), "lost": True, "healthy": False})
        return row
    t, eh, tilt = res["t"], res["eta_hat"], res["tilt_err_deg"]
    ref = eh[np.searchsorted(t, T_REF)]
    k = t >= ONSET
    row["lost"] = res["diverged_at"] is not None or bool(np.any(tilt[k] > 90))
    row["change"] = float(np.max(np.abs(eh[k] - ref)))
    row["max_dev"] = float(np.max(np.abs(eh[k] - 1.0)))
    row["ref_dev"] = float(np.max(np.abs(ref - 1.0)))
    row["floor"] = bool(eh[k].min() <= ETA_MIN + 1e-3)
    row["healthy"] = bool(row["change"] < 0.2 and not row["floor"] and not row["lost"])
    row["alarms"] = len([a for a in ctrl.alarms if a >= ONSET])
    row["tilt_rms_deg"] = float(np.sqrt(np.mean(tilt[k] ** 2)))
    return row


def main():
    sp = specs()
    pool = Pool()
    cal = {n: s for n, s in sp.items() if not s.get("coef")}
    thr, _ = calibrate(pool, cal, CAL_SPEEDS)
    thr["rls/oracle_coef30"] = thr["rls/oracle"]
    print("thresholds", thr, flush=True)
    rows = pool.map(job, [(n, sp[n], V, c, thr[n]) for c in CASES for V in SPEEDS for n in sp])
    keys = sorted({k for r in rows for k in r})
    with open("results/wb_m2.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(rows)
    json.dump(thr, open("results/wb_m2_thresholds.json", "w"))
    R = {(r["variant"], r["wind_case"], r["V"]): r for r in rows}
    names = list(sp)
    L = [f"Wind-bias M2 (docs/wb_m2_protocol.md): wind fades in at 5-7 s, gusts at 9 s; thresholds {thr}", "",
         "largest change of any estimate from its value at 4.95 s (* reaches 0.1), alarms after 5 s in brackets",
         "case          V   " + "".join(f"{n:>19s}" for n in names)]
    for c in CASES:
        for V in SPEEDS:
            cells = []
            for n in names:
                r = R[(n, c, V)]
                cells.append("LOST" if r["lost"] else f"{r['change']:.2f}{'*' if r['floor'] else ' '}({r['alarms']})")
            L.append(f"{c:13s} {V:3.0f}  " + "".join(f"{x:>19s}" for x in cells))
        L.append("")
    allF = [(c, V) for c in F_CASES for V in SPEEDS]
    mod = [(c, V) for c in CASES if c.startswith("turb_mod") for V in SPEEDS]
    L.append("(R1) healthy of 28 steady/gust/light-turbulence cases: "
             + ", ".join(f"{n} {sum(R[(n,) + k]['healthy'] for k in allF)}" for n in names))
    L.append("(R4) healthy of 8 moderate-turbulence cases: "
             + ", ".join(f"{n} {sum(R[(n,) + k]['healthy'] for k in mod)}" for n in names))
    L.append("alarms over the 28 cases: " + ", ".join(f"{n} {sum(R[(n,) + k]['alarms'] for k in allF)}" for n in names))
    for n in ("rls/ground", "rls/oracle"):
        v = [R[(n, c, V)]["tilt_rms_deg"] for c in CASES if c.startswith(("gust", "turb")) for V in (8.0, 12.0)]
        L.append(f"mean RMS tilt over gusts and turbulence at 8 and 12 m/s, {n}: {np.mean(v):.3f} deg")
    txt = "\n".join(L)
    print(txt)
    open("results/wb_m2.txt", "w").write(txt + "\n")


if __name__ == "__main__":
    main()
