"""Wind-bias M1b (5 Dec 2026): flow-angle accuracy needed. Protocol: docs/wb_m1_protocol.md (addendum).
    python analysis/wb_m1b.py -> results/wb_m1b.csv, results/wb_m1b.txt
"""
import csv
import sys
from multiprocessing import Pool
sys.path.insert(0, ".")
from analysis.wb_m1 import job, F_CASES, SPEEDS
from analysis.afd_wind import wind_scenario

SIGMAS = (0.5, 1.0, 2.0)


def main():
    sp = {f"rls/airdata{s:g}": {"kind": "rls_cd", "reset": False, "wind_mode": "airdata", "vane_sigma_deg": s}
          for s in SIGMAS}
    scs = [wind_scenario("wb1b", V, c) for c in F_CASES for V in SPEEDS]
    rows = Pool().map(job, [(n, sp[n], s, float("inf")) for s in scs for n in sp])
    keys = sorted({k for r in rows for k in r})
    with open("results/wb_m1b.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(rows)
    m1 = {(r["variant"], r["wind_case"], float(r["V"])): r for r in csv.DictReader(open("results/wb_m1.csv"))}
    L = ["Wind-bias M1b: noisy vanes (rls, no resets); max |eta_hat - 1| after 3 s (* floor)", "",
         "case          V        ground      oracle" + "".join(f"{n:>16s}" for n in sp)]
    for c in F_CASES:
        for V in SPEEDS:
            g, o = m1[("rls/ground", c, V)], m1[("rls/oracle", c, V)]
            cells = []
            for n in sp:
                r = next(r for r in rows if r["variant"] == n and r["wind_case"] == c and r["V"] == V)
                cells.append("LOST" if r["lost"] else f"{r['max_dev']:.2f}{'*' if r['floor'] else ''}")
            L.append(f"{c:13s} {V:3.0f}  {float(g['max_dev']):9.2f}  {float(o['max_dev']):9.2f}" + "".join(f"{x:>16s}" for x in cells))
    L.append("")
    L.append("healthy of 28: ground " + str(sum(m1[('rls/ground', c, V)]['healthy'] == 'True' for c in F_CASES for V in SPEEDS))
             + ", oracle " + str(sum(m1[('rls/oracle', c, V)]['healthy'] == 'True' for c in F_CASES for V in SPEEDS))
             + ", " + ", ".join(f"{n} {sum(r['healthy'] for r in rows if r['variant'] == n)}" for n in sp))
    txt = "\n".join(L)
    print(txt)
    open("results/wb_m1b.txt", "w").write(txt + "\n")


if __name__ == "__main__":
    main()
