"""AFD figure (3 Dec 2026): diagnostic-recovery map from results/afd_step2.csv,
results/afd_envelope_crlb.csv and results/qp_feasibility.csv.
    python analysis/afd_figures.py  ->  results/fig8_afd_envelope.png
"""
import csv
import glob as _glob
import os
import pathlib
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
sys.path.insert(0, ".")

_plugins = os.environ.get("CS_PLUGINS") or (os.environ["CS_WORKDIR"].rpartition("/claude-science-work/")[0] if os.environ.get("CS_WORKDIR") else os.environ.get("HOME", "")) + "/.claude/plugins/synced/*"
try:
    _helper_files = [f for g in ("", "~g*") for f in _glob.glob(_plugins + "/claude-science" + g + "/skills/sci-core-figure-style/kernel.py") if os.path.isfile(f) and os.access(f, os.R_OK) and (_plugins == os.environ.get("CS_PLUGINS") or os.name == "posix" and all(not s.st_mode & (0o22 if s.st_gid else 2) and s.st_uid in (0, os.getuid()) for s in map(os.stat, [f, *list(pathlib.Path(f).parents)[:8]])))]
    exec(pathlib.Path(max(_helper_files, key=os.path.getctime) if len({f.rpartition("/claude-science")[0] for f in _helper_files}) == 1 else "/helpers-not-found").read_text(encoding="utf-8"))
except OSError:
    print("figure helpers not loaded")
    apply_figure_style = lambda **k: None
    panel_letter = lambda *a, **k: None
    render_check = lambda *a, **k: dict.fromkeys(("overlaps", "outside", "cut", "small", "on_data"), ())

CTRL = [("rls_cd", "no excitation"), ("afd_b0.5", "null space ×½"), ("afd_b1", "null space ×1"),
        ("afd_b2", "null space ×2"), ("afd_yaw", "×1 + heading")]
OK, NO, LOST, NOTISO = "#1f5fa8", "#9aa3ad", "#c23b22", "#e0a030"


def vmin_static():
    """Static minimum airspeed, case 'pitch 0, |sideslip| <= 5 deg' (the paper's recovery criterion)."""
    rows = list(csv.DictReader(open("results/qp_feasibility.csv")))
    case = rows[0]["case"]
    return {(int(r["rotor"]), float(r["eta"])): float(r["v_min"]) for r in rows if r["case"] == case}


def crlb_first_V(psi):
    rows = [r for r in csv.DictReader(open("results/afd_envelope_crlb.csv"))
            if float(r["budget"]) == 1.0 and float(r["psi_budget_deg"]) == psi and float(r["worst_crlb_2s"]) <= 0.1]
    return min(float(r["V"]) for r in rows)


def main(out="results/fig8_afd_envelope.png"):
    # Methods:
    # 1. Closed-loop runs of the quadplane (results/afd_step2.csv): rotor 1 or 2 fails abruptly at 5 s, steady flight at each airspeed.
    # 2. Each controller is RLS-INDI with a change detector that resets the covariance; they differ only in the added excitation.
    # 3. Identified: faulty-rotor estimate within 0.1 of the truth (or of the 0.1 lower bound for a lost rotor) 2 s after the fault;
    #    shown apart when a healthy rotor's estimate is also <= 0.5 at that time (not isolated).
    # 4. Shading: static minimum airspeed for level flight after the fault (results/qp_feasibility.csv, pitch 0, sideslip <= 5 deg).
    # 5. Dashed line: lowest airspeed where the best-case Cramer-Rao bound after 2 s is <= 0.1 (results/afd_envelope_crlb.csv).
    apply_figure_style(sizes=(8, 7, 7))
    rows = [r for r in csv.DictReader(open("results/afd_step2.csv")) if r["rotor"]]
    vmin = vmin_static()
    v_ns, v_yaw = crlb_first_V(0.0), crlb_first_V(1.0)
    fig, axes = plt.subplots(2, 3, figsize=(6.4, 3.9), sharex=True, sharey=True)
    for i, rotor in enumerate((1, 2)):
        for j, eta in enumerate((0.6, 0.3, 0.0)):
            ax = axes[i, j]
            vm = vmin.get((rotor, eta), 0.0)          # eta 0.6: hover-feasible (hover needs eta >= 0.5)
            ax.axvspan(vm, 13, color="#e6eef7", lw=0, zorder=0)
            ax.axvline(v_ns, color="0.35", lw=0.8, ls="--", zorder=1)
            for k, (n, _) in enumerate(CTRL):
                for r in rows:
                    if r["controller"] != n or int(float(r["rotor"])) != rotor or float(r["eta"]) != eta:
                        continue
                    V, y = float(r["V"]), len(CTRL) - 1 - k
                    if r["lost"] == "True":
                        ax.plot(V, y, "x", color=LOST, ms=5, mew=1.2, zorder=3)
                    elif r["identified"] == "True" and r.get("isolated", "True") == "True":
                        ax.plot(V, y, "o", color=OK, ms=5, zorder=3)
                    elif r["identified"] == "True":
                        ax.plot(V, y, "o", color=NOTISO, ms=5, zorder=3)
                    else:
                        ax.plot(V, y, "o", mfc="white", mec=NO, ms=5, mew=1.0, zorder=3)
            ax.set_xlim(-1, 13)
            ax.set_ylim(-0.7, len(CTRL) - 0.3)
            ax.set_xticks([0, 2, 4, 6, 8, 10, 12])
            if i == 0:
                ax.set_title(f"η = {eta:g}" + ("  (rotor lost)" if eta == 0 else ""))
            if j == 0:
                ax.set_ylabel(("front rotor (1)" if rotor == 1 else "rear rotor (2)"), labelpad=4)
            if i == 1:
                ax.set_xlabel("airspeed [m/s]")
    axes[0, 0].set_yticks(range(len(CTRL)))
    axes[0, 0].set_yticklabels([c[1] for c in CTRL][::-1])
    handles = [Line2D([], [], marker="o", ls="", color=OK, ms=5, label="identified within 0.1 at 2 s"),
               Line2D([], [], marker="o", ls="", color=NOTISO, ms=5, label="identified, healthy rotors also ≤ 0.5"),
               Line2D([], [], marker="o", ls="", mfc="white", mec=NO, ms=5, label="not identified"),
               Line2D([], [], marker="x", ls="", color=LOST, ms=5, mew=1.2, label="lost"),
               Patch(color="#e6eef7", label="statically recoverable"),
               Line2D([], [], color="0.35", ls="--", lw=0.8, label=f"best case: bound ≤ 0.1 from {v_ns:g} m/s")]
    fig.legend(handles=handles, loc="lower center", ncol=3, bbox_to_anchor=(0.55, -0.12), frameon=False)
    fig.suptitle("Below 8 m/s most faults are identified without excitation (20 of 23); "
                 "from 8 m/s only with it (18 of 18 against 10 of 18)", x=0.02, ha="left", fontsize=8)
    fig.subplots_adjust(wspace=0.08, hspace=0.25)
    fig.savefig(out)
    found = render_check(fig, final_width_in=7.2, min_pt=7)
    print("layout check:", {k: v for k, v in found.items() if v} or "nothing found")
    plt.close(fig)


if __name__ == "__main__":
    main()
