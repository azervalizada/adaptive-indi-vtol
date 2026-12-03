# Feasibility test for A+ (3 Dec 2026), criteria fixed BEFORE any result

Question: in the quadplane (4 lift rotors + aileron + elevator, G(V) 4x6), can excitation in the
null space of the estimated allocation matrix let RLS identify a rotor fault that today's RLS does
not identify (estimate freezes, mean error 0.15; with eta_min = 0 it locks at zero), and at which
airspeeds is that possible?

Prior work this builds on (not claimed as new): null-space excitation for effectiveness estimation,
Li, Myschik, Holzapfel, JGCD 46(3) 2023 (hexacopter); NDI + null-space excitation + RLS in tiltrotor
transition, Park, Lim, Kim, Suk, AST 168, 111151 (2026). Only their abstracts are available to us,
so the prototype here is a generic null-space excitation ("NS-RLS"), not a reproduction of either.

## Part 1: analysis, no simulation
For V = 0..12 m/s: null space of G(V) scaled by the actuator ranges; the largest rotor-thrust
excitation that fits in a surface budget of 2 deg; the resulting signal-to-noise ratio per rotor
against the measured one-step increment noise (QPRLSSettings.row_noise); Fisher information per
second for each eta_i.

## Part 2: simulation
NS-RLS = today's RLS (same settings) + a two-sine excitation (2.0 and 3.3 Hz) in the null space of
the estimated G, surface amplitude 2 deg, rotor amplitude capped at 1.5 N. Runs: V in {0, 4, 8, 12},
rotor 1 and rotor 2 (front, rear), eta in {0.6, 0.3, 0.0}, abrupt at 5 s; fault-free runs at each V.
Compared with today's RLS, both with eta_min = 0.1 and eta_min = 0.

## Go / no-go (decided now)
GO for A+ if, at V >= 8 m/s (where recovery is possible), NS-RLS
  (a) brings the faulty rotor's estimate within 0.1 of the true eta within 2 s of the fault in at
      least 80 % of the runs (today: frozen, mean error 0.15);
  (b) with eta_min = 0 does not lock (all healthy-rotor estimates > 0.5 at 2 s after the fault);
  (c) is not worse than today's RLS in peak tilt by more than 10 %, and raises the fault-free RMS
      tilt by at most 0.2 deg;
  (d) does not saturate actuators noticeably more often (time at a limit up by < 5 % of the run).
A clear negative (no identification at any V <= 12 m/s) that Part 1 explains is also a result and
goes into the paper; then the decision is A (no new controller in the comparison).
The test is not a tuning exercise: amplitudes and frequencies above are fixed; if they fail, that is
reported, and at most one documented change is allowed.

## The one documented change (3 Dec 2026, after Part 1, before any simulation)
Part 1 (results/ns_capacity.txt): no rotor excitation is possible in hover; from 4 m/s the
Cramer-Rao std of every eta after 1 s is <= 0.11, from 6 m/s <= 0.05. But the one-step rotor
increments of the excitation stay below today's RLS dead-zone (0.05 N) at every V < 10 m/s, so
today's RLS would discard them. NS-RLS therefore runs with threshold = 0 (no dead-zone); the
dead-zone exists to avoid learning from noise when nothing is excited, which the excitation removes.
Everything else equals today's RLS settings.

## Outcome (3 Dec 2026): NO-GO by the criteria above
results/ns_feasibility.txt. At V >= 8 m/s NS-RLS identifies the faulty rotor (error <= 0.1 at 2 s) in
2/6 runs at 8 m/s and 0/6 at 12 m/s (criterion a: >= 80 %): fails. (b) no lock-in with eta_min = 0:
passes (today's RLS: 1 locked run at 4, 8 and 12 m/s each). (c) peak tilt +24 % at 8 m/s and +75 % at
12 m/s against today's RLS: fails; fault-free RMS tilt +0.02 / +0.04 deg: passes. (d) saturation not
worse: passes.
Cause (diagnosed afterwards, verdict unchanged): with continuous excitation, no dead-zone and no
forgetting (today's tuned RLS has forget = 1), the covariance collapses before the fault (trace
3.9e-5 against 4.0e-2 for today's RLS at t = 4.99 s, V = 12, rotor 1, eta 0.3), so after the fault the
estimate moves slowly (0.60 after 4 s instead of 0.30). This is the textbook covariance wind-down; it
would need forgetting or covariance resetting, i.e. a second change, which the plan does not allow.
Part 1 stands on its own: no rotor identifiability in hover; Cramer-Rao std <= 0.11 from 4 m/s.
