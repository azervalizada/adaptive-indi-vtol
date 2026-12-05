"""AFD Step 9 B (5 Dec 2026): robustness of the transition result (Step 7).
Protocol: docs/afd_step9_robustness.md (committed before this script was run).
    python analysis/afd_step9_transition.py  ->  results/afd_step9_transition.csv, .txt
"""
import csv
import json
import sys
from multiprocessing import Pool
sys.path.insert(0, ".")
from analysis.afd_transition import tr_job, FAULT_SPEEDS, ETAS, RAMPS
from analysis.afd_ramp import specs
from src.tr_scenarios import TRScenario

NAMES = ["rls_paper", "sched_empirical"]
# variation sets: (label, accel, rotors (0-based), seed)
SETS = [("seed1", 2.0, (0, 1), 1), ("seed2", 2.0, (0, 1), 2), ("rotors34", 2.0, (2, 3), 0),
        ("accel1", 1.0, (0, 1), 0), ("accel3", 3.0, (0, 1), 0)]


def scenarios():
    out = []
    for lab, a, rotors, seed in SETS:
        out.append((lab, TRScenario("afd9", a, seed=seed)))
        out += [(lab, TRScenario("afd9", a, Vf, r, e, ramp=T, seed=seed))
                for T in RAMPS for e in ETAS for Vf in FAULT_SPEEDS for r in rotors]
    return out


def run(args):
    lab, a = args[0], args[1:]
    row = tr_job(a)
    row["set"] = lab
    row["seed"] = a[2].seed
    return row


def main():
    sp = specs()
    thr = json.load(open("results/afd_step4_thresholds.json"))
    sp["rls_paper"], thr["rls_paper"] = {"kind": "rls_cd"}, float("inf")
    jobs = [(lab, n, sp[n], s, thr[n]) for lab, s in scenarios() for n in NAMES]
    with Pool() as pool:
        rows = pool.map(run, jobs, chunksize=2)
    keys = sorted({k for r in rows for k in r})
    with open("results/afd_step9_transition.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(rows)
    L = ["AFD Step 9 B: transition robustness (docs/afd_step9_robustness.md)", "",
         "set        controller        nominal(alarms|maxdev)  completed  lost  detected  isolated  of"]
    verdict = []
    for lab, *_ in SETS:
        agg = {}
        for n in NAMES:
            nom = next(r for r in rows if r["set"] == lab and r["controller"] == n and r["V_f"] is None)
            fr = [r for r in rows if r["set"] == lab and r["controller"] == n and r["V_f"] is not None]
            ok = [r for r in fr if not r["lost"]]
            agg[n] = dict(nom=nom, comp={(r["V_f"], r["rotor"], r["eta"], r["ramp"]) for r in fr if r.get("completed")},
                          lost=len(fr) - len(ok), det=sum(bool(r.get("detected")) for r in ok),
                          iso=sum(bool(r.get("isolated")) for r in ok), N=len(fr), ok=len(ok))
            a = agg[n]
            nm = "LOST" if nom["lost"] else f"{nom['n_alarms']}|{nom['max_dev']:.3f}"
            L.append(f"{lab:10s} {n:16s}  {nm:>22s}  {len(a['comp']):9d}  {a['lost']:4d}  {a['det']:8d}  {a['iso']:8d}  {a['N']}")
        s, p = agg["sched_empirical"], agg["rls_paper"]
        nom = s["nom"]
        b1 = s["iso"] >= 0.8 * s["ok"]
        b2 = s["iso"] - p["iso"] >= 0.25 * s["N"]
        b3 = len(s["comp"] ^ p["comp"]) <= 2
        b4 = (not nom["lost"]) and nom["n_alarms"] == 0 and nom["max_dev"] < 0.2
        verdict.append(f"  {lab:10s} (B1) iso >= 0.8 of survived {s['iso']}/{s['ok']}: {'pass' if b1 else 'FAIL'}; "
                       f"(B2) margin >= 14: {s['iso'] - p['iso']}: {'pass' if b2 else 'FAIL'}; "
                       f"(B3) completed sets differ by {len(s['comp'] ^ p['comp'])}: {'pass' if b3 else 'FAIL'}; "
                       f"(B4) nominal clean: {'pass' if b4 else 'FAIL'}")
        bad = [r for r in rows if r["set"] == lab and r["controller"] == "sched_empirical" and r["V_f"] is not None
               and not r["lost"] and not r.get("isolated")]
        verdict.append("      not isolated (V_f, rotor, eta, ramp, err_floor, min_healthy): " + "; ".join(
            f"({r['V_f']:g},{r['rotor']},{r['eta']:g},{r['ramp']:g},{r.get('err_floor', float('nan')):.2f},"
            f"{r.get('min_healthy', float('nan')):.2f})" for r in bad))
    L += ["", "Criteria (sched_empirical vs rls_paper):"] + verdict
    txt = "\n".join(L)
    print(txt)
    open("results/afd_step9_transition.txt", "w").write(txt + "\n")


if __name__ == "__main__":
    main()
