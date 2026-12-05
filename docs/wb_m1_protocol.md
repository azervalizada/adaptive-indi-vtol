# Wind-bias diagnosis M1: model mismatch or feedback bias? (written 5 Dec 2026, 11:40, before any run)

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
