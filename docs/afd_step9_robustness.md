# AFD Step 9: robustness of the main results (protocol, 5 Dec 2026)

Written and committed **before** any of the runs below. Motivation: the remaining reviewer objections after v4.1
(external critique, 5 Dec): one simulation configuration, rotors 1 and 2 only, one acceleration and one noise seed in
the transition, and calibration/model errors of the true aircraft not tested for identification (Appendix A tests
tracking only). Code changes made for this step, before any run: a thrust factor `k_rotor` for every lift rotor of
the true aircraft (`QPScenario.rotor_scale`, default 1, used by `make_qp_plant`; the trim divides by it), and the
three scripts below. The full test suite passes with the change (75 tests). Thresholds of the change detector are
the Step 4 values (`results/afd_step4_thresholds.json`), calibrated on the nominal aircraft; they are not recalibrated
for any variation, as a real detector would not know the error.

## B. Transition (analysis/afd_step9_transition.py)

Same grid as Step 7 (fault at reference speed 0, 2, ..., 12 m/s; eta 0.3 and 0; abrupt and 4 s ramp; 56 faults per
set), `rls_paper` (no reset, no excitation) against `sched_empirical`, in five sets that each change one thing:

| set | change from Step 7 |
|---|---|
| seed1, seed2 | sensor-noise seed 1, 2 (Step 7: 0) |
| rotors34 | rotors 3 and 4 (rear-left, front-left) instead of 1 and 2 |
| accel1, accel3 | acceleration 1 and 3 m/s^2 instead of 2 |

Criteria per set (sched_empirical):
- (B1) isolated >= 80 % of the faults it survives (Step 7: 51 of 56);
- (B2) isolated minus rls_paper's isolated >= 14 (25 % of 56; Step 7: 51 vs 17);
- (B3) identification does not change the outcome of the flight: the sets of completed transitions of the two
  controllers differ by at most 2 faults (Step 7: identical);
- (B4) the fault-free transition raises no alarm and keeps every estimate within 0.2 of 1.
The claim "51 of 56 against 17, with the same transitions completed" is called robust if B1-B4 pass in all five sets;
otherwise the paper states the sets in which it fails, with the faults that were not isolated.

## C1. Calibration and model errors of the true aircraft (analysis/afd_step9_params.py)

One error at a time, the controller keeping the nominal model:
inertia (all axes) x0.85 and x1.15; all aerodynamic coefficients of `AERO_KEYS` x0.8 and x1.2 (calm air);
aileron and elevator effectiveness x0.8 and x1.2; thrust of every lift rotor x0.9 and x1.1; plus the nominal case.
Faults: rotors 1, 2; eta 0.6, 0.3, 0; abrupt at 5 s; 4, 8 and 12 m/s; judged 2 s after the fault. Controllers:
`rls_paper`, `afd_b1` (reset + null-space excitation, b = 1), `sched_empirical`. Fault-free flights at 8 and 12 m/s
(seed 1) for the tilt cost and false alarms.

Metrics: identified and isolated as in Steps 2-3 (floor-aware); **localised**: every healthy estimate above 0.5 and
above the largest value the faulty estimate can have given its error (target + err_2s). Localisation does not depend
on the absolute scale of the estimates; identification does.

Criteria at 8-12 m/s (12 faults), for every error:
- (a) lock-in persists: rls_paper isolated <= its nominal count + 2, and fewer than afd_b1;
- (b) afd_b1 localises >= 10 of 12;
- (c) afd_b1 identified: reported, no threshold (see predictions);
- (d) the schedule's fault-free RMS tilt at 12 m/s is below the fixed excitation's;
- (e) sched_empirical isolates >= 10 of 12.

Predictions, written down so that they can be wrong:
- RLS estimates effectiveness relative to the nominal model, so a uniform calibration error looks like a change of
  every rotor. Rotor thrust x1.1 should scale the estimates by about 1.1, inertia x1.15 the moment channels by about
  1/1.15; for the faults tested this keeps the error mostly within 0.1 (largest at eta = 0.6), so (c) should mostly
  hold, and (b) should hold.
- Aerodynamic coefficients in calm air enter through the known part of the regression; at 8-12 m/s the effect is
  expected to be small (the ±30 % test in wind, M2, kept 25 of 28 healthy).
- Surface effectiveness errors are the open case: the null-space excitation moves the surfaces to cancel the rotors,
  so a surface error leaves a residual moment correlated with the excitation, which the regression can attribute to
  the rotors. This may bias identification and may fail (b) or (e); if so the paper states it as a limitation.

## C2. Rotor symmetry (same script, nominal case)

Rotors 3 and 4 at the same grid. The aircraft is mirror-symmetric (rotor 4 front-left mirrors rotor 1 front-right,
rotor 3 rear-left mirrors rotor 2 rear-right, with opposite spin); only the pusher's roll torque (<= 0.2 Nm) and the
noise break the symmetry. Criterion (S): identified counts of rotors 3, 4 within 1 of rotors 1, 2 at every speed,
for every controller. Also reported: the difference of the faulty-rotor error between mirror pairs. (Note: the held-out
schedule test of Step 3 already used rotors 3 and 4.)

## C3. Wind matrix cell E (analysis/wb_m2e.py)

M2 with simulated air-data sensors (vanes 0.5 deg) **and** the ±30 % coefficient draws of M2's oracle-coefficient
variant, same wind cases and thresholds. Completes the 2x2 matrix (air data true/simulated x coefficients
nominal/wrong). Prediction: no better than the sensors alone (10 of 28 healthy, 0 of 8 in moderate turbulence).

## Run order and expected time

B (about 30 min on 2 cores), C1+C2 (about 22 min), C3 (about 3 min). Outcomes are appended below without editing the
text above.

## Outcome (5 Dec 2026, 17:23-17:46): results/afd_step9_transition.txt, afd_step9_params.txt, wb_m2e.txt
No code was changed between the protocol commit and the runs; every script ran once.

**B: all criteria pass in all five sets.** Isolated (excitation by airspeed vs tuned RLS): seed 1 52 vs 18, seed 2 52 vs
18, rotors 3-4 54 vs 22, 1 m/s^2 45 vs 16, 3 m/s^2 52 vs 18 (Step 7: 51 vs 17). Completed: identical for the two
controllers in every set (51, 51, 51, 50, 49). Fault-free transitions: no alarm, largest |eta_hat - 1| 0.072-0.117.
Faults not isolated: in hover or at 2 m/s with eta = 0.3, errors 0.10-0.14 (just above the threshold), and at
1 m/s^2 the 4 s ramps starting at 0-2 m/s (errors 0.17-0.41), which end before the aircraft reaches 8 m/s, where the
excitation switches on: the low-speed ramp mechanism of Step 4. Step 7's own three non-isolated faults: hover eta 0.3
abrupt (errors 0.107, 0.115) and a 4 s ramp at 4 m/s not detected (0.15).

**C1: all criteria pass for every error.** At 8-12 m/s afd_b1 localises 12/12 for every error and identifies 12/12
(11/12 with surface errors); sched_empirical isolates 11-12/12; rls_paper isolates 4-7/12 (nominal 5); the schedule's
fault-free RMS tilt at 12 m/s is about half the fixed excitation's in every case (0.019-0.021 vs 0.038-0.042 deg). No
run lost, no false alarm in fault-free flight. Predictions: the calibration errors shift the estimates as expected
(mean lowest healthy estimate 2 s after the fault, afd_b1, 8-12 m/s: nominal 0.97, rotor x0.9 0.88, rotor x1.1 1.06),
but the faulty-rotor error stays below 0.1 (largest 0.09). The surface error, the case expected to possibly fail,
did not fail any criterion; it gives the largest shift of the healthy estimates (0.83 for x1.2, 1.11 for x0.8) and
the largest faulty-rotor errors (up to 0.11, one fault just over the threshold for each sign).

**C2: (S) passes for every controller** (identified counts within one per speed). Mirror pairs, afd_b1: faulty-rotor
error differs by 0.015 / 0.007 on average at 8 / 12 m/s (max 0.046); at 4 m/s, where a lost rotor is not recovered
and the aircraft tilts to about 50 deg, by up to 0.49.

**C3: as predicted.** Vanes 0.5 deg with the coefficient errors: 10 of 28 healthy, 0 of 8 in moderate turbulence,
the same as the vanes alone.
