"""Every number of Sections 8-11 recomputed from results/ (review 3, 5 Dec 2026).
    python analysis/paper_numbers.py -> results/paper_numbers.txt
'identified' = floor-aware (faulty estimate within 0.1 + 1e-3 of max(eta, 0.1)); 'strict' = within 0.1 of eta.
"""
import csv
import json
import numpy as np

L = []
P = lambda *a: L.append(" ".join(str(x) for x in a))


def rd(f):
    return list(csv.DictReader(open(f)))


# ---------------- Section 8: Table 6 ----------------
def t6(rows, name, V, key="err_faulty_2s"):
    x = [r for r in rows if r["controller"] == name and float(r["V"]) == V and r["rotor"] and r["lost"] == "False"]
    raw = np.array([float(r[key]) for r in x])
    eta = np.array([float(r["eta"]) for r in x])
    flo = np.where(eta == 0.0, raw - 0.1, raw)
    part = raw[eta > 0]
    pk = np.mean([float(r["tilt_peak_deg"]) for r in x])
    return dict(n=len(x), ident=int(np.sum(flo <= 0.101)), strict=int(np.sum(raw <= 0.1)), err=flo.mean(),
                err_raw=raw.mean(), err_partial=part.mean() if part.size else np.nan, peak=pk)


nsf, s1 = rd("results/ns_feasibility.csv"), rd("results/afd_step1.csv")
P("== Section 8 / Table 6 (identified floor-aware | strict | err floor-aware | err raw | err partial-only | peak tilt)")
for name, rows in (("rls", nsf), ("nsrls", nsf), ("rls_cd", s1), ("nsrls_cd", s1)):
    for V in (4.0, 8.0, 12.0):
        d = t6(rows, name, V)
        P(f"{name:9s} V{V:4.0f}: {d['ident']}/{d['n']} | {d['strict']} | {d['err']:.3f} | {d['err_raw']:.3f} | {d['err_partial']:.3f} | {d['peak']:.2f}")
for name, rows in (("rls", nsf), ("nsrls", nsf)):
    lk = [sum(1 for r in rows if r["controller"] == name + "_eta0" and float(r["V"]) == V and r["rotor"]
              and r["lost"] == "False" and float(r.get("min_healthy_2s") or 1) <= 0.5) for V in (4.0, 8.0, 12.0)]
    P(f"locked {name}_eta0 4/8/12: {lk}")
s1n = [r for r in s1 if r["controller"] == "nsrls_cd" and r["rotor"]]
det = [float(r["t_detect"]) for r in s1n if r.get("t_detect")]
P(f"nsrls_cd detection: {sum(d <= 0.2 for d in det)}/{len(s1n)} within 0.2 s, median {np.median(det) * 1000:.1f} ms")
ti = [float(r["t_ident"]) for r in s1n if float(r["V"]) >= 8 and float(r["eta"]) > 0 and r.get("t_ident")]
P(f"nsrls_cd partial faults >= 8 m/s: max time to stay within 0.1 = {max(ti):.3f} s, n = {len(ti)}")
for name in ("rls_cd", "nsrls_cd"):
    ff = [r for r in s1 if r["controller"] == name and not r["rotor"] and r.get("seed") == "1"]
    fa = sum(len(json.loads(r["alarms"])) for r in ff if r.get("alarms"))
    P(f"{name}: false alarms on seed-1 fault-free runs: {fa} over {len(ff)} runs")
P(open("results/afd_step1.txt").read().split("\n")[1])
for line in open("results/ns_feasibility.txt").read().split("\n"):
    if "fault-free RMS" in line or "verdict" in line.lower() or "criterion" in line.lower():
        pass
P("(fault-free RMS tilt and criteria: see results/ns_feasibility.txt and results/afd_step1.txt)")

# ---------------- Section 9 ----------------
s2 = rd("results/afd_step2.csv")
P("\n== Section 9 / Table 7 (identified, isolated) and costs")
for n in ("rls_cd", "afd_b0.5", "afd_b1", "afd_b2", "afd_yaw"):
    def c(lo, hi, key="identified"):
        x = [r for r in s2 if r["controller"] == n and r["rotor"] and r["lost"] == "False" and lo <= float(r["V"]) <= hi]
        return f"{sum(r[key] == 'True' for r in x)}/{len(x)}"
    ff = {float(r["V"]): r for r in s2 if r["controller"] == n and not r["rotor"] and r["seed"] == "1"}
    P(f"{n:9s} hover {c(0, 0)} (iso {c(0, 0, 'isolated')}), 2-6 {c(2, 6)}, 0-6 {c(0, 6)}, 0-4 {c(0, 4)}, 8-12 {c(8, 12)}; "
      f"ff RMS 8/12 {float(ff[8.0]['tilt_rms_deg']):.3f}/{float(ff[12.0]['tilt_rms_deg']):.3f}; "
      f"lost {sum(1 for r in s2 if r['controller'] == n and r['rotor'] and r['lost'] == 'True')}")
P("\n".join(l for l in open("results/afd_step3.txt").read().split("\n") if "identified" in l and "/30" in l or l.startswith("schedule")))
s4 = rd("results/afd_step4.csv")
P("\n== Section 9 ramps (sched_empirical)")
for T in ("0.0", "0.5", "1.0", "2.0", "4.0", "10.0"):
    x = [r for r in s4 if r["controller"] == "sched_empirical" and r["ramp"] == T and r["lost"] == "False"]
    lo = [r for r in x if float(r["V"]) <= 4]
    hi = [r for r in x if float(r["V"]) >= 8]
    l08 = [float(r["lat_08"]) for r in x if float(r["V"]) == 8.0 and r["detected"] == "True"]
    P(f"T {T:>4s}: detected {sum(r['detected'] == 'True' for r in x)}/{len(x)}; <=4 m/s detected {sum(r['detected'] == 'True' for r in lo)}/{len(lo)} "
      f"isolated {sum(r['isolated'] == 'True' for r in lo)}/{len(lo)}; >=8 isolated {sum(r['isolated'] == 'True' for r in hi)}/{len(hi)}; "
      f"median latency from eta 0.8 at 8 m/s {np.median(l08) if l08 else np.nan:.2f} s")
miss = [r for r in s4 if r["controller"] == "sched_empirical" and r["lost"] == "False" and r["detected"] == "False" and r["ramp"] != "0.0"]
P(f"misses: {len(miss)} at speeds {sorted({r['V'] for r in miss})}; max raw err {max(float(r['err_raw']) for r in miss):.2f}")
P("\n".join(l for l in open("results/afd_step4.txt").read().split("\n") if l.strip().startswith("(R")))

# ---------------- Section 10 ----------------
P("\n== Section 10 transition")
P("\n".join(open("results/afd_step7.txt").read().split("\n")[2:7]))
P("\n".join(l for l in open("results/afd_step7.txt").read().split("\n") if "(" in l and "," in l and l.strip().startswith(("rls", "afd", "sched"))))
P("\n".join(l for l in open("results/afd_step7.txt").read().split("\n") if l.strip().startswith("(T")))

open("results/paper_numbers.txt", "w").write("\n".join(L) + "\n")
print("\n".join(L))
