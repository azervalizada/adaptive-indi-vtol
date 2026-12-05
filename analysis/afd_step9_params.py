"""AFD Step 9 C1+C2 (5 Dec 2026): calibration and model errors of the true aircraft; rotor symmetry.
Protocol: docs/afd_step9_robustness.md (committed before this script was run).
    python analysis/afd_step9_params.py  ->  results/afd_step9_params.csv, .txt
"""
import csv
import json
import sys
from dataclasses import replace
from multiprocessing import Pool
import numpy as np
sys.path.insert(0, ".")
from analysis.afd_common import job
from analysis.afd_ramp import specs
from src.qp_scenarios import QPScenario, Fault, AERO_KEYS

SPEEDS = (4.0, 8.0, 12.0)
ETAS = (0.6, 0.3, 0.0)
NAMES = ["rls_paper", "afd_b1", "sched_empirical"]
PERT = {"nominal": {},
        "J-15%": {"J_scale": (0.85, 0.85, 0.85)}, "J+15%": {"J_scale": (1.15, 1.15, 1.15)},
        "aero-20%": {"aero_scale": tuple((k, 0.8) for k in AERO_KEYS)},
        "aero+20%": {"aero_scale": tuple((k, 1.2) for k in AERO_KEYS)},
        "surf-20%": {"surf_scale": (0.8, 0.8)}, "surf+20%": {"surf_scale": (1.2, 1.2)},
        "rotor-10%": {"rotor_scale": 0.9}, "rotor+10%": {"rotor_scale": 1.1}}


def scenarios():
    out = []
    for p, kw in PERT.items():
        rotors = (0, 1, 2, 3) if p == "nominal" else (0, 1)       # C2: rotors 3 and 4 only at nominal
        out += [(p, replace(QPScenario("afd9", V, Fault(r, e, 5.0)), **kw)) for V in SPEEDS for r in rotors for e in ETAS]
        out += [(p, replace(QPScenario("val", V, seed=1), **kw)) for V in (8.0, 12.0)]
    return out


def run(args):
    p, a = args[0], args[1:]
    row = job(a)
    row["pert"] = p
    sc = a[2]
    if sc.fault is not None and "err_2s" in row:
        # localised: every healthy estimate is above 0.5 and above the largest value the faulty estimate can have
        # given its error (target + err_2s), 2 s after the fault; does not depend on the absolute scale of the estimates
        row["localised"] = bool(row["min_healthy_2s"] > 0.5 and row["err_2s"] + max(sc.fault.eta, 0.1) < row["min_healthy_2s"])
    return row


def main():
    sp = specs()
    thr = json.load(open("results/afd_step4_thresholds.json"))
    sp["rls_paper"], thr["rls_paper"] = {"kind": "rls_cd"}, float("inf")
    jobs = [(p, n, sp[n], s, thr[n]) for p, s in scenarios() for n in NAMES]
    with Pool() as pool:
        rows = pool.map(run, jobs, chunksize=2)
    keys = sorted({k for r in rows for k in r})
    with open("results/afd_step9_params.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(rows)

    def cnt(p, n, Vs, rotors, key):
        fr = [r for r in rows if r["pert"] == p and r["controller"] == n and r["V"] in Vs and r.get("rotor") in rotors]
        ok = [r for r in fr if not r["lost"]]
        return sum(bool(r.get(key)) for r in ok), len(fr) - len(ok), len(fr)

    def ff(p, n, V, key):
        r = next(r for r in rows if r["pert"] == p and r["controller"] == n and r["V"] == V and not r.get("rotor"))
        return np.nan if r["lost"] else r.get(key, np.nan)

    L = ["AFD Step 9 C1: model and calibration errors of the true aircraft (docs/afd_step9_robustness.md)",
         "rotors 1, 2; eta 0.6/0.3/0; abrupt at 5 s; judged 2 s later. Cells: identified / isolated / localised (lost)", ""]
    hdr = f"{'pert':10s} {'ctrl':16s} " + "  ".join(f"{V:>16g}" for V in SPEEDS) + "   ff RMS tilt 8 / 12 m/s, alarms 8 / 12"
    L.append(hdr)
    for p in PERT:
        for n in NAMES:
            cells = []
            for V in SPEEDS:
                i, l, N = cnt(p, n, (V,), (1, 2), "identified")
                s, _, _ = cnt(p, n, (V,), (1, 2), "isolated")
                c, _, _ = cnt(p, n, (V,), (1, 2), "localised")
                cells.append(f"{i}/{s}/{c} ({l})")
            L.append(f"{p:10s} {n:16s} " + "  ".join(f"{x:>16s}" for x in cells)
                     + f"   {ff(p, n, 8.0, 'tilt_rms_deg'):.4f} / {ff(p, n, 12.0, 'tilt_rms_deg'):.4f}, "
                       f"{len(json.loads(next(r for r in rows if r['pert'] == p and r['controller'] == n and r['V'] == 8.0 and not r.get('rotor')).get('alarms', '[]')))}"
                       f" / {len(json.loads(next(r for r in rows if r['pert'] == p and r['controller'] == n and r['V'] == 12.0 and not r.get('rotor')).get('alarms', '[]')))}")
        L.append("")
    hi = (8.0, 12.0)
    L.append("Criteria (8-12 m/s, 12 faults):")
    nom_rls = cnt("nominal", "rls_paper", hi, (1, 2), "isolated")[0]
    for p in PERT:
        a = cnt(p, "rls_paper", hi, (1, 2), "isolated")[0]
        b = cnt(p, "afd_b1", hi, (1, 2), "isolated")[0]
        bl = cnt(p, "afd_b1", hi, (1, 2), "localised")[0]
        bi = cnt(p, "afd_b1", hi, (1, 2), "identified")[0]
        se = cnt(p, "sched_empirical", hi, (1, 2), "isolated")[0]
        c_s, c_b = ff(p, "sched_empirical", 12.0, "tilt_rms_deg"), ff(p, "afd_b1", 12.0, "tilt_rms_deg")
        L.append(f"  {p:10s} (a) lock-in: rls_paper isolated {a} <= {nom_rls}+2 and < afd_b1 {b}: "
                 f"{'pass' if a <= nom_rls + 2 and a < b else 'FAIL'}; (b) afd_b1 localised {bl}/12 >= 10: "
                 f"{'pass' if bl >= 10 else 'FAIL'}; (c) afd_b1 identified {bi}/12 (reported); "
                 f"(d) sched cost at 12 m/s {c_s:.4f} < b1 {c_b:.4f}: {'pass' if c_s < c_b else 'FAIL'}; "
                 f"(e) sched isolated {se}/12 >= 10: {'pass' if se >= 10 else 'FAIL'}")
    L += ["", "C2 symmetry at nominal (identified/isolated per speed): rotors 1,2 vs rotors 3,4"]
    for n in NAMES:
        c12 = [cnt("nominal", n, (V,), (1, 2), "identified")[0] for V in SPEEDS]
        c34 = [cnt("nominal", n, (V,), (3, 4), "identified")[0] for V in SPEEDS]
        ok = all(abs(x - y) <= 1 for x, y in zip(c12, c34))
        L.append(f"  {n:16s} rotors 1,2 {c12}  rotors 3,4 {c34}  (S) within 1 per speed: {'pass' if ok else 'FAIL'}")
    # mirror pairs: rotor 4 <-> 1, rotor 3 <-> 2
    L.append("  faulty-rotor estimate 2 s after the fault, mirror pairs (afd_b1): |diff| mean / max")
    d = []
    for V in SPEEDS:
        for e in ETAS:
            for r, m in ((1, 4), (2, 3)):
                A = next(x for x in rows if x["pert"] == "nominal" and x["controller"] == "afd_b1" and x["V"] == V and x.get("rotor") == r and x["eta"] == e)
                B = next(x for x in rows if x["pert"] == "nominal" and x["controller"] == "afd_b1" and x["V"] == V and x.get("rotor") == m and x["eta"] == e)
                if "err_2s" in A and "err_2s" in B:
                    d.append(abs(A["err_2s"] - B["err_2s"]))
    L.append(f"    |err(r) - err(mirror)| mean {np.mean(d):.3f}, max {np.max(d):.3f} over {len(d)} pairs")
    txt = "\n".join(L)
    print(txt)
    open("results/afd_step9_params.txt", "w").write(txt + "\n")


if __name__ == "__main__":
    main()
