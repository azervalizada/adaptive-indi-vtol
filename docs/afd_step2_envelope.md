# AFD Step 2: diagnostic-recovery envelope (mapping, written 3 Dec 2026 23:45 before the sweep)

> Note added 5 Dec 2026 after review 3 (C2): clock times written in this file were estimates made while working and some
> contradict the git commit times; the commit history is the record. For Steps 1-4 the protocol and its results were
> committed together, so the order of writing and running is not verifiable from git.


Step 1 was a NO-GO by its criteria, but showed the mechanism (reset + excitation identifies all eta > 0
faults at V >= 8 m/s within 0.53 s). Azer asked to continue with Steps 2 and 3 regardless. Step 2 is a
map, not a go/no-go test.

## 2a Best case (no simulation): analysis/afd_envelope_crlb.py
Worst-rotor Cramer-Rao std after 2 s for V = 0..12 m/s, budgets x0.25..x2, with and without the
yaw-differential rotor pattern (heading allowed to swing).

## 2b Closed loop: analysis/afd_step2.py
Controllers: rls_cd (no excitation); afd with null-space budget b in {0.5, 1, 2}; afd_yaw (b = 1 plus
the yaw-differential pattern, 1.5 N per rotor, 2.6 Hz). All with the Step 1 detector; the threshold
of each is calibrated as in Step 1 (1.5 x largest z in seed-0 fault-free flight at all speeds).
V in {0, 2, 4, 6, 8, 10, 12}; rotor 1 (front) and 2 (rear); eta in {0.6, 0.3, 0.0}; abrupt at 5 s.
Fault-free seed-1 runs: false alarms and the cost of the excitation (RMS tilt, peak heading error).
Identified (changed from Step 1 because of its floor flaw, decided before this sweep):
|eta_hat - max(eta, eta_min)| <= 0.1 + 1e-3 at 2 s after the fault.
Recovery (from the same runs): not lost and 'recovered' as in the paper's metrics; static recovery
boundary from results/qp_feasibility.txt.

## Added after the first 2b run (3 Dec 23:45), before looking at the values
The figure showed lost-rotor faults "identified" even at 0-2 m/s. The identification criterion only
checks the faulty rotor, so it would also count a run in which every estimate fell to the 0.1 floor.
Added: min_healthy_2s (lowest healthy-rotor estimate at 2 s) and isolated = identified and
min_healthy_2s > 0.5 (the lock-in test of the A+ protocol). Step 2b and 3 re-run for these columns
(deterministic, other values unchanged).

## Outcome (3 Dec 2026, 23:55): results/afd_step2.txt, results/afd_envelope_crlb.txt, results/fig8_afd_envelope.png
2a (best case): with attitude and heading held, no rotor information in hover; worst CRLB <= 0.1 after
2 s from 4 m/s (budget x1), 3 m/s (x2), 5 m/s (x0.5). Adding the yaw-differential rotor pattern at
1.5 N gives 0.081 in hover; its open-loop heading swing is about 0.04 deg, so the heading budget does
not bind, the rotor amplitude does.
2b (closed loop, identified at 2 s; isolation equal to identification in all but 2 runs):
- no excitation (rls_cd): 20 of 23 non-lost runs at 0-6 m/s, but 10 of 18 at 8-12 m/s. At low speed the
  fault transient itself moves the rotors enough; at high speed the wing carries the load and the
  rotors move little.
- null-space excitation, budget x1: 18 of 18 at 8-12 m/s, but worse than no excitation at 0-4 m/s
  (8 of 17), where it adds no rotor information and runs without the dead-zone.
- budget x0.5: 17 of 18 at 8-12 m/s at half the fault-free tilt cost (RMS 0.011-0.019 vs 0.024-0.039 deg).
- heading pattern (x1 + 1.5 N): 3 of 5 in hover (2 isolated) against 1 of 5 without it, but no better
  than no excitation (4 of 5); fault-free peak heading error 0.05-0.06 deg.
- identification at 2-4 m/s happens below the static recovery speed for eta 0.3 and 0 (the aircraft is
  not lost in 4 s but not recovered either).

## Re-run 5 Dec 2026 with the basis-invariant excitation
counts within 1 of the first run (budget 1 at 0-4 m/s 7/17 instead of 8/17;
heading pattern in hover 3/6 with no run lost); conclusions unchanged.
