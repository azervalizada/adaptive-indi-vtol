# Wind-bias M2: wind after convergence (written 5 Dec 2026 before the runs; commit precedes the results commit)

Why: review 3 (C1, M5). In M1 the steady wind and the turbulence faded in at 1-3 s, while RLS (learning from
0.5 s, covariance p0, no forgetting) was still in its high-gain phase, and drift was measured as |eta_hat - 1|
after 3 s; part of the "steady-wind drift" was this onset. M1 also could not separate "model error" from
"closed-loop correlation": the oracle removes the disturbance, so both explanations predict no drift.

## Changes against M1
- Wind (steady part and turbulence) fades in over 5-7 s, after the estimator has converged; gusts at 9 s
  (1 s); t_end 15 s. Same ten wind cases, V = 0, 4, 8, 12 m/s, plant seed 0.
- Main measure: largest change of any rotor estimate from its value at 4.95 s (before any wind), over
  t >= 5 s ("change"). Also |eta_hat - 1| and whether an estimate reaches the 0.1 bound.
  healthy := change < 0.2 and no estimate at the bound.
- Vane noise: a different seed per wind case (1000 + case index); still white per 2 ms sample, low-passed
  20 ms; below 3 m/s measured airspeed the airdata mode uses the ground velocity (stated in the paper).

## Variants (all without resets unless stated)
rls/ground, rls/pitot, rls/airdata0.5, rls/airdata1, rls/airdata2, rls/oracle,
rls/oracle_coef30 (true air velocity, but every aerodynamic coefficient of the true aircraft x U(0.7, 1.3),
one draw per wind case, seed 500 + case index: exact air data, wrong model),
sched/ground, sched/oracle, sched_reset/oracle (excitation by airspeed WITH the change detector and resets;
threshold calibrated as before in calm air).

## What is reported (no pass/fail; this is a diagnosis)
(R1) healthy counts over the 28 steady/gust/light-turbulence cases per variant;
(R2) rls/oracle_coef30 against rls/oracle: does model error alone, with exact air data, bring the drift back?
     If yes, the statement is "an unmodelled aerodynamic disturbance, whatever its source, biases the
     closed-loop regression", not "air data".
(R3) sched_reset/oracle: alarms and healthy count (the proposed system with exact air data).
(R4) the moderate-turbulence cases separately.

Note: before this file was committed, one smoke test was run to check the script (light turbulence seed 1,
8 m/s, rls/ground and rls/oracle_coef30: change 0.63 and 0.13). Nothing above was changed after it.
