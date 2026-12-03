"""AFD Step 3 (3 Dec 2026): airspeed-scheduled excitation on held-out conditions.
Protocol: docs/afd_step3_schedule.md (fixed before Step 2b results).
    python analysis/afd_step3.py  ->  results/afd_step3.csv, results/afd_step3.txt
"""
import csv
import json
import sys
from multiprocessing import Pool
import numpy as np
sys.path.insert(0, ".")
from analysis.afd_common import job, calibrate
from analysis.afd_step2 import summarise
from src.qp_scenarios import QPScenario, Fault

TEST_SPEEDS = (3.0, 5.0, 7.0, 9.0, 11.0)
CAL_SPEEDS = (0.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0)
ROTORS = (2, 3)
ETAS = (0.6, 0.3, 0.0)
OPTIONS = {"rls_cd": (0.0, 0.0), "afd_b0.5": (0.5, 0.0), "afd_b1": (1.0, 0.0), "afd_b2": (2.0, 0.0),
           "afd_yaw": (1.0, 1.5)}


def theory_table():
    rows = [r for r in csv.DictReader(open("results/afd_envelope_crlb.csv")) if float(r["psi_budget_deg"]) == 0]
    tab = {}
    for V in range(0, 13):
        ok = sorted(float(r["budget"]) for r in rows if int(r["V"]) == V and float(r["worst_crlb_2s"]) <= 0.05)
        tab[V] = (ok[0], 0.0) if ok else (1.0, 1.5)
    return tab


def empirical_table():
    rows = list(csv.DictReader(open("results/afd_step2.csv")))
    tab = {}
    for V in CAL_SPEEDS:
        best = None
        for n in OPTIONS:
            fr = [r for r in rows if r["controller"] == n and float(r["V"]) == V and r["rotor"]]
            idf = sum(r["identified"] == "True" and r["lost"] == "False" for r in fr)
            ff = [r for r in rows if r["controller"] == n and float(r["V"]) == V and not r["rotor"]
                  and r["seed"] == "1" and r["lost"] == "False"]
            cost = float(ff[0]["tilt_rms_deg"]) if ff else np.inf
            key = (-idf, cost)
            if best is None or key < best[0]:
                best = (key, n)
        tab[int(V)] = OPTIONS[best[1]]
    return tab


class Schedule:
    """Picklable V -> (b, a_yaw): value at the next lower tabulated speed."""
    def __init__(self, table):
        self.speeds = sorted(table)
        self.table = table

    def __call__(self, V):
        lower = [s for s in self.speeds if s <= V + 1e-9]
        return self.table[lower[-1] if lower else self.speeds[0]]


def main():
    th, em = theory_table(), empirical_table()
    specs = {"afd_b1": {"kind": "afd", "b": 1.0},
             "afd_yaw": {"kind": "afd", "b": 1.0, "a_yaw": 1.5},
             "sched_theory": {"kind": "afd", "schedule": Schedule(th)},
             "sched_empirical": {"kind": "afd", "schedule": Schedule(em)}}
    pool = Pool()
    thr, rows_cal = calibrate(pool, specs, CAL_SPEEDS)
    print("schedules: theory", th, "\nempirical", em, "\nthresholds", thr, flush=True)
    scs = [QPScenario("afd3", V, Fault(r, e, 5.0), seed=2) for V in TEST_SPEEDS for r in ROTORS for e in ETAS]
    scs += [QPScenario("val", V, seed=2) for V in TEST_SPEEDS]
    rows = pool.map(job, [(n, specs[n], s, thr[n]) for s in scs for n in specs])
    for r in rows:                                   # summarise() reads fault-free rows of seed 1
        if not r.get("rotor"):
            r["seed"] = 1
    allrows = rows_cal + rows
    keys = sorted({k for r in allrows for k in r})
    with open("results/afd_step3.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(allrows)
    txt = summarise(rows, list(specs), TEST_SPEEDS,
                    f"AFD Step 3 held-out test (docs/afd_step3_schedule.md); fault-free rows are seed 2\n"
                    f"schedule theory {th}\nschedule empirical {em}\nthresholds {thr}")
    L = [txt, "Criteria against afd_b1:"]
    def agg(n):
        fr = [r for r in rows if r["controller"] == n and r.get("rotor")]
        ok = [r for r in fr if not r["lost"]]
        ff = [r for r in rows if r["controller"] == n and not r.get("rotor") and not r["lost"]]
        return (sum(bool(r.get("identified")) for r in ok), len(fr) - len(ok),
                sum(bool(r.get("isolated")) for r in ok),
                float(np.mean([r["tilt_rms_deg"] for r in ff])), float(np.mean([r["tilt_peak_deg"] for r in ok])))
    # a = (identified, lost, isolated, fault-free RMS tilt, peak tilt)
    ref = agg("afd_b1")
    for n in specs:
        a = agg(n)
        L.append(f"  {n:16s} identified {a[0]}/30 (isolated {a[2]}, lost {a[1]}), fault-free RMS tilt {a[3]:.4f} deg, "
                 f"peak tilt {a[4]:.3f} deg" + ("" if n == "afd_b1" else
                 f"  -> (i) {'pass' if a[0] >= ref[0] else 'FAIL'}, (ii) {'pass' if a[3] < ref[3] else 'FAIL'}, "
                 f"(iii) {'pass' if a[4] <= 1.1 * ref[4] else 'FAIL'}"))
    txt = "\n".join(L)
    print(txt)
    open("results/afd_step3.txt", "w").write(txt + "\n")


if __name__ == "__main__":
    main()
