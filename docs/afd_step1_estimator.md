# AFD Step 1: does a change detector with covariance reset let RLS use the information?

> Note added 5 Dec 2026 after review 3 (C2): clock times written in this file were estimates made while working and some
> contradict the git commit times; the commit history is the record. For Steps 1-4 the protocol and its results were
> committed together, so the order of writing and running is not verifiable from git.


Written 3 Dec 2026, 23:20, BEFORE any simulation of the new variants. Follows docs/feasibility_A_plus.md
(NO-GO, cause: covariance wind-down).

## Question
At V >= 8 m/s the Cramer-Rao bound (results/ns_capacity.txt) says the faulty rotor's eta could be known
to <= 0.02 within 2 s, but NS-RLS identifies 2/12 faults (error <= 0.1 at 2 s) because its covariance
has collapsed before the fault. If the estimator detects the change and reopens its covariance, does
identification approach the bound, and is the excitation needed for that?

## Variants (everything else = the tuned RLS / NS-RLS of results/ns_feasibility.csv)
- rls_cd:   tuned RLS (dead-zone 0.05) + change detection + covariance reset. No excitation.
- nsrls_cd: NS-RLS (excitation 2 deg / 1.5 N, 2.0 + 3.3 Hz, no dead-zone) + change detection + reset.
eta_min = 0.1 for both (as the paper's RLS).

## Change detector (fixed now)
On every regression row that RLS uses, before the update: weighted innovation e = y - Phi eta_hat,
normalised innovation squared NIS = e' (Phi P Phi' + I)^-1 e (chi^2 with 4 dof if the noise were white).
z = exponentially weighted mean of NIS, time constant 50 ms. Alarm when z > threshold.
On alarm: P := p0 I (p0 = 0.01, the tuned initial value), z := 0, no further alarm for 0.5 s.
Threshold: calibrated on the fault-free runs with seed 0 at V = 0, 4, 8, 12 m/s (after warm-up):
threshold = 1.5 x the largest z seen there, one threshold per variant for all speeds.

## Runs
Faults: rotor 1 and 2 (front, rear), eta in {0.6, 0.3, 0.0}, abrupt at 5 s, V in {0, 4, 8, 12} m/s
(the 24 scenarios of the A+ test). Fault-free: seed 0 (calibration) and seed 1 (validation) at each V.
Baselines rls and nsrls are taken from results/ns_feasibility.csv (same code, unchanged).

## Criteria (decided now), for nsrls_cd at V >= 8 m/s (12 fault runs)
(a) faulty-rotor estimate within 0.1 of the truth 2 s after the fault in >= 80 % of the runs;
(b) detection: an alarm within 0.2 s of the fault in >= 80 % of all 24 fault runs; no alarm in any
    seed-1 fault-free run;
(c) peak tilt not more than 10 % above today's RLS; fault-free RMS tilt at most 0.2 deg above;
(d) actuator saturation time not up by more than 5 % of the run.
rls_cd is reported against the same criteria: if it passes (a) too, the excitation is not what
makes identification possible, and Step 3 (optimised excitation) loses its reason.

No tuning: the time constant, factor 1.5, p0 and the 0.5 s hold-off are fixed here. If the detector
fails, that is the result.

## Outcome (3 Dec 2026, 23:40): NO-GO by the criteria as written; mechanism confirmed
results/afd_step1.txt, results/afd_step1.csv. Thresholds: rls_cd 3.01, nsrls_cd 8.45.
(a) nsrls_cd identifies 4/6 at 8 m/s and 4/6 at 12 m/s = 8/12 (criterion >= 80 %): fails.
    All four failures are eta = 0 faults whose estimate sits on the eta_min = 0.1 floor (error
    0.1000-0.1048): the criterion "error <= 0.1" cannot be met for eta = 0 when the estimate may not go
    below 0.1. This is a flaw of the criterion, written by me and not noticed beforehand; it is reported,
    not repaired after the fact. All eight eta > 0 faults at V >= 8 are within 0.1 by 0.53 s (median 0.13 s).
    Mean error at 2 s: 0.049 / 0.039 at 8 / 12 m/s, against 0.090 / 0.275 for NS-RLS without reset.
(b) alarm within 0.2 s in 24/24 fault runs (median 4 ms; corrected 5 Dec, first written as 3 ms); no alarm in the seed-1 fault-free runs: passes.
(c) peak tilt 0.68 vs 0.74 deg at 8 m/s (-8 %), 0.53 vs 0.45 deg at 12 m/s (+18 %): fails at 12 m/s;
    fault-free RMS tilt +0.02 / +0.04 deg: passes.
(d) saturation not up: passes.
Without excitation (rls_cd) the reset alone identifies 3/6 and 1/6 at 8 / 12 m/s, so at these speeds
the excitation is what supplies the information once the covariance is reopened.
At 4 m/s nsrls_cd is worse (2/6, mean error 0.19): the rotors are at a limit much of the time
(saturation fraction 0.84), so the excitation is clipped. The best-case bound ignores this.

## Re-run 5 Dec 2026 with the basis-invariant excitation (review 3, C3b)
(a) 8/12 as written (floor-aware 12/12), (b) passes,
(c) now passes (peak tilt 0.69 vs 0.74 deg at 8 m/s, 0.44 vs 0.45 deg at 12 m/s), (d) passes; at 4 m/s NS-RLS with reset 2/6 (floor-aware).
