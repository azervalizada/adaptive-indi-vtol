"""AFD Step 5 (4 Dec 2026): wind without faults. Protocol: docs/afd_step5_wind.md.
    python analysis/afd_wind.py  ->  results/afd_step5.csv, results/afd_step5.txt
WScenario and WIND_CASES are reused by Step 6 (ramp + wind).
"""
import csv
import json
import sys
from dataclasses import dataclass
from multiprocessing import Pool
import numpy as np
sys.path.insert(0, ".")
from analysis.afd_common import make
from analysis.afd_ramp import specs
from src.qp_controllers import make_qp_plant
from src.qp_sim import simulate_qp
from src.qp_scenarios import QPScenario
from src.qp_wind import WindField

SPEEDS = (0.0, 4.0, 8.0, 12.0)
T_END = 12.0
LAT, VERT = (0.0, 1.0, 0.0), (0.0, 0.0, -1.0)
WIND_CASES = {
    "calm": dict(),
    "steady_cross3": dict(steady=(0.0, 3.0, 0.0)),
    "steady_head3": dict(steady=(-3.0, 0.0, 0.0)),
    "gust_lat2": dict(gusts=((6.0, 1.0, tuple(2.0 * np.array(LAT))),)),
    "gust_up2": dict(gusts=((6.0, 1.0, tuple(2.0 * np.array(VERT))),)),
    "gust_lat4": dict(gusts=((6.0, 1.0, tuple(4.0 * np.array(LAT))),)),
    "turb_light_s1": dict(sigma=0.5, seed=1), "turb_light_s2": dict(sigma=0.5, seed=2),
    "turb_mod_s1": dict(sigma=1.5, seed=1), "turb_mod_s2": dict(sigma=1.5, seed=2),
}


@dataclass(frozen=True)
class WScenario(QPScenario):
    wind_case: str = "calm"
    wind_fn: object = None


def wind_scenario(name, V, case, fault=None, t_end=T_END):
    return WScenario(name, V, fault, wind_case=case, wind_fn=WindField(t_end=t_end + 1.0, **WIND_CASES[case]))


def free_job(args):
    name, spec, sc, thr = args
    ctrl = make(spec, thr)
    row = {"controller": name, "V": sc.V, "wind_case": sc.wind_case}
    try:
        res = simulate_qp(make_qp_plant(sc), ctrl, sc.V, t_end=T_END, wind_fn=sc.wind_fn)
    except Exception as e:
        row.update({"error": repr(e), "lost": True})
        return row
    t, eh, tilt = res["t"], res["eta_hat"], res["tilt_err_deg"]
    k = t >= 3.0
    row["lost"] = res["diverged_at"] is not None or bool(np.any(tilt[k] > 90))
    row["alarms"] = json.dumps([round(a, 3) for a in ctrl.alarms])
    row["n_alarms"] = len([a for a in ctrl.alarms if a >= 3.0])
    row["max_dev"] = float(np.max(np.abs(eh[k] - 1.0)))
    row["min_eta_hat"] = float(np.min(eh[k]))
    row["tilt_rms_deg"] = float(np.sqrt(np.mean(tilt[k] ** 2)))
    row["tilt_peak_deg"] = float(np.max(tilt[k]))
    row["Va_min"], row["Va_max"] = float(np.min(res["Va"][k])), float(np.max(res["Va"][k]))
    return row


def main():
    sp = specs()
    thr = json.load(open("results/afd_step4_thresholds.json"))
    # diagnostic variants (no detector): the paper's RLS and the schedule without resets
    sp["rls_paper"], thr["rls_paper"] = {"kind": "rls_cd"}, float("inf")
    sp["sched_noreset"], thr["sched_noreset"] = sp["sched_empirical"], float("inf")
    scs = [wind_scenario("wind", V, c) for c in WIND_CASES for V in SPEEDS]
    rows = Pool().map(free_job, [(n, sp[n], s, thr[n]) for s in scs for n in sp])
    keys = sorted({k for r in rows for k in r})
    with open("results/afd_step5.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(rows)
    L = [f"AFD Step 5: wind, no fault (docs/afd_step5_wind.md); thresholds {thr}", "",
         "case / V: per controller  alarms | max |eta_hat - 1| | RMS tilt [deg] | peak tilt [deg]"]
    for c in WIND_CASES:
        for V in SPEEDS:
            cells = []
            for n in sp:
                r = next(r for r in rows if r["controller"] == n and r["V"] == V and r["wind_case"] == c)
                cells.append("LOST" if r["lost"] else
                             f"{r['n_alarms']} | {r['max_dev']:.3f} | {r['tilt_rms_deg']:.3f} | {r['tilt_peak_deg']:.2f}")
            L.append(f"  {c:14s} V {V:4.0f}:  " + "   ".join(f"{n}: {x}" for n, x in zip(sp, cells)))
        L.append("")
    s = {(r["wind_case"], r["V"]): r for r in rows if r["controller"] == "sched_empirical"}
    b = {(r["wind_case"], r["V"]): r for r in rows if r["controller"] == "rls_cd"}
    w1 = [k for k in s if k[0] in ("calm", "steady_cross3", "steady_head3") and (s[k]["lost"] or s[k]["n_alarms"] > 0)]
    w2 = [k for k in s if (k[0].startswith("gust") or k[0].startswith("turb_light")) and (s[k]["lost"] or s[k]["max_dev"] >= 0.2)]
    w3 = [k for k in s if not k[0].startswith("turb_mod") and not s[k]["lost"] and not b[k]["lost"]
          and s[k]["tilt_rms_deg"] > 1.1 * b[k]["tilt_rms_deg"]]
    L += ["Criteria (sched_empirical):",
          f"  (W1) alarms in calm/steady wind: {w1 or 'none'} -> {'pass' if not w1 else 'FAIL'}",
          f"  (W2) estimate off by >= 0.2 in gusts/light turbulence: {w2 or 'none'} -> {'pass' if not w2 else 'FAIL'}",
          f"  (W3) RMS tilt > 1.1 x rls_cd: {w3 or 'none'} -> {'pass' if not w3 else 'FAIL'}"]
    txt = "\n".join(L)
    print(txt)
    open("results/afd_step5.txt", "w").write(txt + "\n")


if __name__ == "__main__":
    main()
