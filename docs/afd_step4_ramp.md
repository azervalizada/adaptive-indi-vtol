# AFD Step 4: gradually developing rotor faults, no wind (written 4 Dec 2026, 00:05, before any run)

> Note added 5 Dec 2026 after review 3 (C2): clock times written in this file were estimates made while working and some
> contradict the git commit times; the commit history is the record. For Steps 1-4 the protocol and its results were
> committed together, so the order of writing and running is not verifiable from git.


Question: do the change detector (Steps 1-3: NIS mean over 50 ms, threshold from calm fault-free
flight) and the airspeed-scheduled excitation still work when the rotor loses effectiveness linearly
over a time T instead of at once?

## Runs
Controllers: rls_cd (no excitation), afd_b1 (null-space excitation, budget x1), sched_empirical (the
Step 3 schedule: no excitation below 8 m/s, b 1 at 8-9.9 m/s, b 0.5 from 10 m/s). Thresholds
recalibrated exactly as in Steps 2-3 (1.5 x largest z in seed-0 calm fault-free flight, V 0..12).
Faults: rotor 1 (front) and 2 (rear), final eta in {0.3, 0.0}, linear ramp from 1 starting at 5 s over
T in {0 (abrupt, reference), 0.5, 1, 2, 4, 10} s. V in {0, 4, 8, 12} m/s. Run until 4 s after the ramp ends.

## Measures (three kept apart, as asked)
- detection: first alarm after the ramp starts; latency from the start and from the moment eta(t)
  crosses 0.8; "missed" if no alarm by the end of the run;
- estimation: raw error |eta_hat - eta| of the faulty rotor 2 s after the ramp ends, and the floor-aware
  error |eta_hat - max(eta, eta_min)|; for eta = 0 also whether the estimate reached the 0.1 floor;
- isolation: floor-aware error <= 0.1 + 1e-3 and every healthy-rotor estimate > 0.5 at that time;
- flight: lost, recovered, peak tilt.

## Criteria (decided now), for sched_empirical
(R1) detection: an alarm in >= 90 % of the non-lost ramp runs (T > 0), at every T;
(R2) isolation 2 s after the ramp ends: at V >= 8 m/s, for every T, at least as many runs as in the
     abrupt case (T = 0) minus one;
(R3) no more runs lost than rls_cd.
Expectation written down beforehand: the 50 ms detector is built for steps; for T = 10 s the change
per 50 ms is small and it may miss. If it misses, the covariance stays wound down and the estimate
should freeze as in the paper. That would be reported, not fixed in this step.

## Outcome (4 Dec 2026, 00:20): results/afd_step4.txt, results/afd_step4.csv
(R1) detection, sched_empirical: T 0.5 s 16/16, 1 s 15/16, 2 s 12/16, 4 s 11/16, 10 s 13/16 -> FAIL.
     All 13 misses are at 0 and 4 m/s, where the schedule has no excitation. At 8 and 12 m/s every ramp
     is detected; latency from the moment eta crosses 0.8 grows with T (median at 8 m/s: -0.05 s for
     0.5 s, 1.1 s for 4 s, 4.0 s for 10 s; at 12 m/s 0.3 s for 4 s, 1.1 s for 10 s).
(R2) isolation at V >= 8 m/s 2 s after the ramp ends: 8, 8, 8, 7, 8, 7 of 8 for T = 0..10 s -> pass.
(R3) lost: 1 each for rls_cd, afd_b1, sched_empirical -> pass.
What it means: Step 2's "below 8 m/s the fault identifies itself" holds for abrupt faults only. A
fault that develops over 2-10 s at low speed makes no transient; nothing is detected, the covariance
stays wound down and the estimate freezes (errors up to 0.97 at 4 m/s; corrected 5 Dec, first written as 0.87), as in the paper's RLS. At low
speed a slow fault would need either excitation or a detector for slow drift (e.g. CUSUM); neither was
tried here (one change at a time).

## Re-run 5 Dec 2026 with the basis-invariant excitation
identical counts and verdicts (the schedule has no excitation below 8 m/s).
