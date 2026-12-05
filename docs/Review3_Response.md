# Response to review 3 (5 Dec 2026)

Review: independent reviewer, branch `paper-v3` at commit 3c3c962 (REVIEW3.md, kept outside the repository).
Verdict: major revision. Every finding was checked; all critical and major findings were confirmed and acted on.
Changes are on branch `paper-v3` after commit 3c3c962.

## Critical

**C1 - "the model, not the feedback" does not follow from the oracle test.** Agreed. The oracle removes the
unmodelled disturbance, so both explanations predict no drift; and the paper's own moment-gust result shows that an
unmodelled disturbance alone biases the closed-loop regression. The claim is withdrawn everywhere (abstract,
highlight 5, contribution 4, Section 11, Discussion, Conclusion). New wording: the error of the modelled
aerodynamics enters the regression as an unmodelled disturbance and the closed loop correlates it with the rotor
increments. Added test M2 (docs/wb_m2_protocol.md, committed before its results): wind after convergence, the oracle
with +-30 % aerodynamic coefficient errors (exact air data, wrong model), and the oracle with resets.
Result (results/wb_m2.txt): with ground velocity 9 of 28 steady/gust/light-turbulence cases stay healthy (same as
before the change of onset), with the true air velocity 28 of 28 (and 8 of 8 in moderate turbulence); with the true air
velocity but +-30 % coefficient errors 25 of 28 and 3 of 8 (drift up to 0.65 in the updraft and moderate turbulence), i.e.
the drift follows whatever aerodynamics are unmodelled; with excitation and the true air velocity changes stay <= 0.05 at
8 m/s, and with resets added all 28 light cases stay healthy without alarms while moderate turbulence (3-13 alarms per
flight) drifts by 0.29-0.41. Section 11 and Table 8 were rewritten on this test; the first test is summarised in one
paragraph.

**C2 - pre-registration only partly verifiable; timestamps.** Agreed. The paper now states which protocols were
committed before their results (null-space prototype, Steps 5 and 7, M1, M2) and that for Steps 1-4 protocol and
results were committed together, so their order rests on our log. The clock times written inside the protocol files
were estimates and several contradict the commits; they are corrected in a note at the top of each affected file
rather than silently edited. The measure `isolated` is stated in Section 4 as added after the first map was seen.

**C3a - "best case" mislabelled.** Agreed. Renamed "white-noise approximation" everywhere (text, captions, figure
labels). New analysis `analysis/crlb_spectrum.py` (results/crlb_spectrum.txt): the moment rows have 0.003-0.16 (2.0 Hz) and 0.03-0.48 (3.3 Hz) of the white level, the thrust row 1.4 and 3.8 times;
the bound with the measured spectrum is 2.0-4.2 times smaller and <= 0.1 from 2 m/s. The reviewer's numbers are reproduced.
The text now says the approximation errs in both directions (spectrum: conservative; actuator limits, model error,
bounded estimator: optimistic).
**C3b - bound and excitation depend on the numerical null-space basis.** Agreed and fixed in code:
`src/qp_nsrls.canonical_null` gives an orthonormal basis aligned with the principal directions of its rotor part with
fixed signs; the online excitation starts from it and stays continuous by the closest rotation (invariant to the
basis LAPACK returns). Test `tests/test_review3.py::test_null_basis_independent_of_row_transform`. All
excitation-dependent analyses were re-run (results/ regenerated, old values kept in git). No verdict changed; counts
changed by at most 2 (transition 52 -> 51 isolated; held-out schedule check: fixed excitation 26 -> 24, schedule 26;
Step 1 criterion (c) now passes at 12 m/s, 0.44 vs 0.45 deg). The paper says so. Versions pinned in requirements.txt.
**C3c - ordering depends on the recovery constraints.** Agreed; qualified in highlight 2, Section 8 and Discussion
(with free pitch and 20 deg sideslip the lost rotor is recoverable from 4-4.5 m/s).

## Major

- **M1 two definitions / tolerance.** Table 6 now gives both (floor-aware, and in brackets the criterion as first
  written); partial-fault errors reported separately (0.022 / 0.011); tolerance 0.101 and the up-to-0.2 band for lost
  rotors stated in Section 4; Fig. 5 caption says raw error.
- **M2 detector calibration.** Section 3.4 states the same-seed calibration and the small validation; the "none" is
  corrected (one false alarm in hover for the reset without excitation).
- **M3 schedule check.** Called a consistency check; absolute cost (0.009 deg) given; single-fault decisions at 6 and
  8 m/s stated; isolation given beside identification.
- **M4 ramps.** Low-speed isolation per ramp duration reported (0-3 of 8 for 0.5-4 s ramps, 6 of 7 abrupt), with the
  mechanism measured (detector fires while the ramp is in progress); highlight 4 revised.
- **M5 wind protocol.** Addressed by M2 (onset after convergence, change from a pre-wind reference, vane seeds per
  case, low-speed fallback stated, oracle with resets). The unsupported claim about air data on small aircraft removed.
- **M6 generalisations.** Abstract and highlights reworded ("every RLS variant tested", counts and definitions,
  "isolated", one acceleration / two rotors / one seed, "unaffected by the wrong estimate", simulation of one airframe).
- **M7 gap-closed filter.** Disclosed in Section 4 with n and the unfiltered values (recomputed from qp_runs.csv:
  grid and sweep within 2 points; Monte Carlo L1 147 -> 172, RLS and MRAC within 3; ranking unchanged).
- **M8 appendix.** RLS estimate drift with doubled noise (0.32 mean, 0.35 worst) and the rls_eta0 forgetting factor
  0.995 stated.
- **M9 novelty and references.** Textbook roots stated in the Introduction with ten added references (Fortescue 1981,
  Salgado 1988, Page 1954, Basseville and Nikiforov 1993, Niemann 2006, Forssell and Ljung 1999, Klein and Morelli 2006,
  Tjonnas and Johansen 2008, Atmaca et al. 2026, Ul Haq et al. 2026); contribution 2 reworded as "how known failure
  modes appear". Not added: Bar-Shalom 2001, Simandl 2009, Blanke 2016, Mehra 1974, Grauer and Morelli 2015,
  Grondman 2018 (not needed for a claim in the text).
- **M10 mao2023.** Moved: it estimates propeller damage; bibliographic details corrected.
- **M11 code.** Settings copied, vane seed configurable, tests for the wind modes and the wind field, versions pinned.
  `wind_true` stays in the measurement dictionary but is documented as read only by the oracle/airdata modes.

## Minor
1 abstract uses the common set and says so; 2 second L1 exception added; 3 Fig. 5 recovery bar labelled as baseline
INDI, caption gives 6-8 m/s over all controllers; 4 per-direction limit stated; 5 delay grid stated; 6 claim titles
removed from Figs. 5 and 6; 7 naming sentence added; 8 turbulence ramp stated (M2: after convergence); 9 length:
the linear delay analysis moved to Appendix B (Section 7 keeps a summary); the manuscript is 36 pages in the
elsarticle preprint format because of the additions requested; the quadrotor section is kept as the second vehicle of Q1; 10 DOIs added, mao2023 and harkegard2002 corrected; 11 AST comment removed (resized tables kept); 12 model facts
recomputed (`analysis/model_facts.py`: rotor roll authority 17 Nm, aileron equal at 13.5 m/s, wing share 19/42/65 %
at 8/12/15 m/s; the earlier "8.6 Nm at 9-10 m/s" used a different, unstated definition and is replaced), 0.003 m
traced to results/stage1b_sweep.csv, the untraceable 13.5 Hz removed.

## Not done
- No new estimator (instrumental variables, lock-in): outside this revision.
- The comparison simulations (Sections 5-7) were not re-run: they do not use the null-space excitation.

## Follow-up (5 Dec): literature read in full
The five works previously known only from abstracts (Li 2023, Park 2026, Lovas 2026, Strack van Schijndel 2023, Zyadat 2023)
were read in full. The Introduction now states their methods and results precisely (Li: Fisher-information trace, allocation
parameters, no faults; Park: NDI not INDI, coefficient errors up to 50 %, no excitation -> forward transition failed; Lovas:
yaw relaxed to create the null space, lock-in on rotor speed, current and power; Strack: real ejected-propeller flights,
30-130 ms; Zyadat: linearised longitudinal model, elevator faults, unknown-input observer). Sections 8-10 link to them where
relevant. The "only abstracts" limitation sentence was removed. None of the five already does what the paper claims as new.

## Follow-up (5 Dec): robustness checks (external critique, protocol docs/afd_step9_robustness.md)
Pre-registered (commit d17d78f before any run) and all criteria passed: transition result with two more noise seeds,
rotors 3-4 and 1 / 3 m/s^2 (isolated 45-54 of 56 vs 16-22 for tuned RLS, same completed transitions); identification
at 8-12 m/s with inertia ±15 %, aerodynamic coefficients ±20 %, surface effectiveness ±20 %, rotor thrust ±10 %
(localised 12/12 throughout; estimates shift with calibration errors, as predicted); rotor 3-4 symmetry; wind cell E
(vanes + coefficient errors: 10/28, as vanes alone). Paper: new Section 12 and Table 9, mechanism table (Table 10),
wind table with cell E, appendix table of all tests, limitations updated.
