"""Wind-bias M2, cell E (5 Dec 2026, step 9 C3): simulated air-data sensors (vanes 0.5 deg) AND coefficient errors.
Protocol: docs/afd_step9_robustness.md. Same cases, wind and coefficient draws as analysis/wb_m2.py.
    python analysis/wb_m2e.py  ->  results/wb_m2e.csv, results/wb_m2e.txt
"""
import csv
import json
import sys
from multiprocessing import Pool
sys.path.insert(0, ".")
from analysis.wb_m2 import job, SPEEDS, CASES, F_CASES

NAME = "rls/airdata0.5_coef30"
SPEC = {"kind": "rls_cd", "reset": False, "wind_mode": "airdata", "vane_sigma_deg": 0.5, "coef": True}


def main():
    thr = json.load(open("results/wb_m2_thresholds.json"))["rls/airdata0.5"]
    with Pool() as pool:
        rows = pool.map(job, [(NAME, SPEC, V, c, thr) for c in CASES for V in SPEEDS])
    keys = sorted({k for r in rows for k in r})
    with open("results/wb_m2e.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(rows)
    R = {(r["wind_case"], r["V"]): r for r in rows}
    allF = [(c, V) for c in F_CASES for V in SPEEDS]
    mod = [(c, V) for c in CASES if c.startswith("turb_mod") for V in SPEEDS]
    txt = (f"Wind-bias M2 cell E ({NAME}, docs/afd_step9_robustness.md)\n"
           f"(R1) healthy of 28: {sum(R[k]['healthy'] for k in allF)}\n"
           f"(R4) healthy of 8 moderate-turbulence cases: {sum(R[k]['healthy'] for k in mod)}\n"
           f"alarms over the 28 cases: {sum(R[k]['alarms'] for k in allF)}")
    print(txt)
    open("results/wb_m2e.txt", "w").write(txt + "\n")


if __name__ == "__main__":
    main()
