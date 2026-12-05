# AFD Step 5: wind without faults (written 4 Dec 2026, 00:20, before any run)

> Note added 5 Dec 2026 after review 3 (C2): clock times written in this file were estimates made while working and some
> contradict the git commit times; the commit history is the record. For Steps 1-4 the protocol and its results were
> committed together, so the order of writing and running is not verifiable from git.


Question: does the change detector, calibrated in calm air, raise alarms in wind, and do those resets
harm the estimates or the flight? Does the excitation cost more in wind?

## Wind model (src/qp_wind.py; plant only, the controllers see only their sensors)
The aerodynamics already use the air-relative velocity (quadplane.py, v_rel = R'(v - wind)); until now
the wind could only be constant. New: steady part fading in between 1 and 3 s (the flight starts
trimmed in calm air), 1-cos gusts, and turbulence as a first-order Gauss-Markov process per axis
(std sigma horizontal, sigma/2 vertical, correlation time 1 s), a simple stand-in, not Dryden spectra.

## Cases (t_end 12 s; gusts start at 6 s and last 1 s)
calm; steady crosswind 3 m/s (from the west); steady headwind 3 m/s; lateral gust 2 m/s; vertical gust
2 m/s (updraft); lateral gust 4 m/s; light turbulence (sigma 0.5 m/s, seeds 1, 2); moderate turbulence
(sigma 1.5 m/s, seeds 1, 2). V in {0, 4, 8, 12} m/s. Controllers rls_cd, afd_b1, sched_empirical with
the Step 4 thresholds (calibrated in calm air, unchanged).

## Measures (after 3 s)
alarms; largest deviation of any rotor estimate from 1 (no fault, so the truth is 1 for all four);
lowest estimate; RMS and peak tilt error.

## Criteria (decided now), for sched_empirical
(W1) calm and steady wind: no alarm;
(W2) gusts and light turbulence: every estimate stays within 0.2 of 1 (alarms are counted but allowed
     if they do no harm);
(W3) RMS tilt in each case not more than 10 % above rls_cd's in the same case.
Moderate turbulence is reported without a criterion.
Expectation written down: the detector threshold comes from calm air, so gusts and turbulence will
likely raise alarms; the question is what a reset does then.

Added 00:25, after a smoke test of three cases at 8 m/s (steady crosswind, 4 m/s gust, moderate
turbulence) had shown alarms and estimates drifting by 0.47-0.9, before the full run: two diagnostic
variants without the detector (threshold infinite), rls_paper (= the paper's RLS) and sched_noreset,
to tell whether the drift comes from the resets or from the estimator itself. No criterion for them.

## Outcome (4 Dec 2026, 00:45): FAIL on all three criteria. results/afd_step5.txt, results/afd_step5.csv
(W1) alarms in steady crosswind at 8 and 12 m/s (1 and 2): FAIL.
(W2) estimates off by >= 0.2 in 17 of 20 gust / light-turbulence cases, often down to the 0.1 floor: FAIL.
(W3) RMS tilt above 1.1 x rls_cd in 7 cases: FAIL, but this criterion was badly chosen: in calm air the
     reference rls_cd has 0.002-0.003 deg RMS tilt, so any excitation exceeds 10 % (0.015-0.019 deg);
     in gusts and turbulence the RMS tilt of all controllers is within a few % of each other.
The diagnostic variants show that the detector is not the root cause:
- the paper's RLS without any detector (rls_paper) also drifts: 0.35-0.75 in lateral gusts at 8-12 m/s,
  0.76-0.9 in a 2 m/s updraft, 0.5-0.9 in light and moderate turbulence. The paper never tested the
  quadplane in gusts or turbulence (only constant wind and moment disturbances);
- the resets make it worse (the estimate relearns from disturbed data; 15-18 alarms in turbulence);
- the excitation without resets (sched_noreset) reduces the drift in lateral gusts at 8-12 m/s
  (0.12-0.36 against 0.35-0.75), not in updrafts.
Mechanism (diagnostic analysis/afd_wind_rows_diag.py, paper RLS with single rows switched off): the drift
comes through the moment rows and the thrust row alike (updraft in hover: all rows 0.76, roll+pitch+yaw
0.25, thrust only 0.81; turbulence at 8 m/s: 0.6-0.9 for every subset).
CORRECTION 5 Dec 2026: the next paragraph was written as a finding but is only a hypothesis. The row test
cannot tell it apart from a second cause, pointed out in review: KnownPart computes the nominal
aerodynamics from the GROUND velocity while the plant uses the air-relative velocity, so in wind the
known part itself is wrong. The steady-headwind case already points that way (no drift without
excitation, 0.39 with it: a steady wind cannot create feedback correlation). Separated in
docs/wb_m1_protocol.md (branch wind-bias-diagnosis). Hypothesis as first written: closed-loop
identification bias: INDI moves the rotors in response to the gust, so the regressor (rotor increments)
is correlated with the unmodelled aerodynamic disturbance, and least squares attributes the disturbance to
rotor effectiveness. Excitation that is independent of the disturbance helps, which is consistent with
the lower drift of sched_noreset.
Consequence for the plan: Step 6 (ramp + wind) would only repeat this failure; it is not run. What would
address it is an estimator that learns only from the part of the data correlated with the excitation
(instrumental variables / lock-in, as Lovas 2026 does for hover). That is a new estimator, not a test, and
is left for Azer to decide.

## Re-run 5 Dec 2026 with the basis-invariant excitation
(W1), (W2) identical; (W3) one more case. Superseded for the paper by
docs/wb_m2_protocol.md (wind after convergence).
