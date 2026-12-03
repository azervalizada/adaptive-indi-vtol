"""AFD Step 2b (3 Dec 2026): closed-loop diagnostic-recovery map. Protocol: docs/afd_step2_envelope.md.
    python analysis/afd_step2.py  ->  results/afd_step2.csv, results/afd_step2.txt
"""
import csv
import json
import sys
from multiprocessing import Pool
import numpy as np
sys.path.insert(0, ".")
from analysis.afd_common import job, calibrate
from src.qp_scenarios import QPScenario, Fault

SPEEDS = (0.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0)
ROTORS = (0, 1)
ETAS = (0.6, 0.3, 0.0)
SPECS = {"rls_cd": {"kind": "rls_cd"},
         "afd_b0.5": {"kind": "afd", "b": 0.5},
         "afd_b1": {"kind": "afd", "b": 1.0},
         "afd_b2": {"kind": "afd", "b": 2.0},
         "afd_yaw": {"kind": "afd", "b": 1.0, "a_yaw": 1.5}}


def summarise(rows, names, speeds, title):
    L = [title, ""]
    for n in names:
        L.append(n)
        for V in speeds:
            fr = [r for r in rows if r["controller"] == n and r["V"] == V and r.get("rotor")]
            ff = [r for r in rows if r["controller"] == n and r["V"] == V and not r.get("rotor") and r["seed"] == 1]
            ok = [r for r in fr if not r["lost"]]
            idf = [r for r in ok if r.get("identified")]
            iso = [r for r in ok if r.get("isolated")]
            rec = [r for r in ok if r.get("recovered")]
            tid = [r["t_ident"] for r in ok if r.get("t_ident") is not None]
            fa = sum(len(json.loads(r["alarms"])) for r in ff if "alarms" in r)
            f0 = ff[0] if ff and not ff[0]["lost"] else {}
            L.append(f"  V {V:4.0f}: lost {len(fr) - len(ok)}/{len(fr)}, recovered {len(rec)}, identified {len(idf)}/{len(ok)} (isolated {len(iso)}), "
                     f"median t_ident {np.median(tid) if tid else np.nan:.2f} s, "
                     f"peak tilt {np.mean([r['tilt_peak_deg'] for r in ok]) if ok else np.nan:.2f} deg | fault-free: "
                     f"RMS tilt {f0.get('tilt_rms_deg', np.nan):.3f} deg, peak heading {f0.get('heading_peak_deg', np.nan):.2f} deg, "
                     f"false alarms {fa}")
        L.append("")
    return "\n".join(L)


def main():
    pool = Pool()
    thr, rows_cal = calibrate(pool, SPECS, SPEEDS)
    print("thresholds", thr, flush=True)
    scs = [QPScenario("afd2", V, Fault(r, e, 5.0)) for V in SPEEDS for r in ROTORS for e in ETAS]
    scs += [QPScenario("val", V, seed=1) for V in SPEEDS]
    rows = pool.map(job, [(n, SPECS[n], s, thr[n]) for s in scs for n in SPECS])
    allrows = rows_cal + rows
    keys = sorted({k for r in allrows for k in r})
    with open("results/afd_step2.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(allrows)
    txt = summarise(rows, list(SPECS), SPEEDS, f"AFD Step 2b (docs/afd_step2_envelope.md); thresholds {thr}")
    print(txt)
    open("results/afd_step2.txt", "w").write(txt + "\n")


if __name__ == "__main__":
    main()
