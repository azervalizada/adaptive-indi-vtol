# AFD Step 5: wind without faults (written 4 Dec 2026, 00:20, before any run)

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
