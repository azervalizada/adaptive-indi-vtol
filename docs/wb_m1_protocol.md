# Wind-bias diagnosis M1: model mismatch or feedback bias? (written 5 Dec 2026, 11:40, before any run)

> Note added 5 Dec 2026 after review 3 (C2): clock times written in this file were estimates made while working and some
> contradict the git commit times; the commit history is the record. For Steps 1-4 the protocol and its results were
> committed together, so the order of writing and running is not verifiable from git.


Branch wind-bias-diagnosis (from afd-envelope). Background: AFD Step 5 (docs/afd_step5_wind.md): in
gusts and turbulence the rotor-effectiveness estimates drift even without a fault, also for the
paper's RLS. Two candidate causes, not yet separated:
(1) model mismatch: KnownPart computes the nominal aerodynamics from the ground velocity, the plant
    from the air-relative velocity; in wind the "known part" is wrong;
(2) feedback bias: INDI moves the rotors in response to the disturbance, so the regressor correlates
    with whatever disturbance is left unmodelled.

## Variants: 2 estimators x 3 aerodynamic models (6), no resets anywhere
Estimators: rls = the paper's RLS; sched = RLS + the Step 3 airspeed-scheduled null-space excitation.
Both carry the Step 1 detector in monitor-only mode: alarms are counted ("would-be alarms") but the
covariance is never reset, so the estimates are those of the estimator alone.
Models (KnownPart.wind_mode): ground (the paper), pitot (body-x speed from the measured airspeed,
low-passed 0.1 s; lateral and vertical from the ground velocity: what a pitot tube can correct),
oracle (true air-relative velocity; an upper bound, not a design).
Detector thresholds: calibrated per variant as before (1.5 x largest z in seed-0 calm flight, V 0..12).

## Cases (same wind profiles, plant seed and turbulence seeds for every variant: matched)
The ten wind cases of Step 5 (calm, steady crosswind 3, steady headwind 3, lateral gust 2 and 4,
updraft 2, light turbulence seeds 1 and 2, moderate turbulence seeds 1 and 2) at V = 0, 4, 8, 12 m/s.
Measures after 3 s: largest |eta_hat - 1| over the four rotors (max_dev) and per rotor, time-mean
deviation, whether any estimate touches the 0.1 floor, would-be alarms, RMS tilt.
healthy := max_dev < 0.2 and no estimate at the floor.

## Decision rules (fixed now)
Let F = the non-calm, non-moderate cases (steady, gusts, light turbulence; 7 cases x 4 speeds) in
which rls/ground is not healthy.
(D1) share of F in which rls/oracle is healthy: >= 75 % -> model mismatch dominates;
     <= 25 % -> feedback bias (or another cause) dominates; otherwise both matter.
(D2) among the F cases where rls/oracle is healthy, share where rls/pitot is healthy:
     >= 75 % -> a pitot correction is enough in practice.
(D3) sched/oracle against rls/oracle (healthy counts over all 28 cases): does excitation help once the
     model is right?
(D4) would-be alarms in steady wind and light turbulence, per variant.
Next step (fixed now): if D1 is not "model mismatch dominates" -> M2, an instrumental-variable RLS
using the excitation as instrument. If D1 is "mismatch dominates" and D2 holds -> adopt the pitot
model and go to fault + wind tests (M4). If D1 holds and D2 does not -> stop and report: the
remaining fix needs flow-angle sensing or wind estimation, which is Azer's call.
Moderate turbulence is reported without a rule.

## Outcome (5 Dec 2026, 11:30): model mismatch dominates. results/wb_m1.txt, results/wb_m1.csv
(D1) rls/oracle is healthy in 19 of the 19 cases where rls/ground is not: model mismatch dominates.
     With the true air-relative velocity in KnownPart the paper's RLS stays within 0.02-0.16 of 1 in every
     wind case, moderate turbulence included (e.g. light turbulence 8 m/s: 0.60 -> 0.02; 2 m/s updraft
     8 m/s: 0.90 at the floor -> 0.14). The feedback-bias hypothesis of AFD Step 5 is not supported.
(D2) rls/pitot is healthy in 0 of 19: correcting only the axial speed does not help; the error is in
     the flow angles (sideslip from crosswind and lateral gusts, angle of attack from vertical gusts).
(D3) healthy over 28 cases: ground 9 / 9, pitot 8 / 10, oracle 28 / 28 (rls / sched).
(D4) would-be alarms: rls/oracle still 128 (its calm-air threshold, 3.0, is low for turbulence);
     sched/oracle 0 (threshold 8.4).
By the rule fixed beforehand this is a stop: the remaining fix needs flow-angle information or wind
estimation. One further diagnostic (M1b, below) asks how good that information must be; it decides
nothing about how to obtain it.

## M1b addendum (written 11:35, before running): how accurate must the flow angles be?
The oracle is what ideal air data give: v_rel = Va (cos a cos b, sin b, sin a cos b). New KnownPart mode
'airdata': Va from the pitot (low-passed 0.1 s), angle of attack a and sideslip b from simulated vanes
= truth + white noise sigma, low-passed 20 ms; below 3 m/s measured airspeed the vanes are taken as
unusable and the ground velocity is used (my pick). sigma in {0.5, 1, 2} deg. rls only, the 7 F-case
winds at 0, 4, 8, 12 m/s; same healthy definition. Reported: healthy count per sigma against
oracle (28) and ground (9). No decision rule beyond reporting.

## M1b outcome (5 Dec 2026, 11:50): realistic air data do not reproduce the oracle. results/wb_m1b.txt
Healthy of 28: ground 9, oracle 28, vanes with 0.5 / 1 / 2 deg noise: 11 / 9 / 7.
Follow-up diagnostic (analysis/wb_m1b_lag_diag.py; light turbulence 8 m/s, updraft 8 m/s, steady
crosswind 12 m/s; max |eta_hat - 1|):
  perfect air data                                  0.02 / 0.14 / 0.02  (= oracle)
  + pitot noise 0.2 m/s, unfiltered                 0.08 / 0.42 / 0.14
  + pitot low-pass 0.1 s, no noise                  0.05 / 0.14 / 0.01
  + vane low-pass 20 ms, no noise                   0.50 / 0.43 / 0.03
  + vane noise 0.5 deg, no filter                   0.17 / 0.51 / 0.50
The estimator is extremely sensitive to the air data: 0.5 deg of vane noise or a 20 ms vane lag is
enough to move estimates by 0.4-0.5. Reason (to be confirmed, not tested): RLS regresses on one-step
(2 ms) increments, so any error in the increment of the modelled aerodynamics enters y directly and,
where it follows the aircraft's motion (lag), correlates with the rotor increments.
Conclusion of M1/M1b: in this setup the wind problem is a model problem, not a detector problem and
not (mainly) feedback bias; correcting the model with sensors would need air data far better than
small UAV vanes. Stop here, as fixed beforehand; options for Azer in the session summary.
