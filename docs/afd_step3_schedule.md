# AFD Step 3: airspeed-scheduled excitation (written 3 Dec 2026, 23:55, before Step 2b results)

> Note added 5 Dec 2026 after review 3 (C2): clock times written in this file were estimates made while working and some
> contradict the git commit times; the commit history is the record. For Steps 1-4 the protocol and its results were
> committed together, so the order of writing and running is not verifiable from git.


Question: does choosing the excitation by airspeed beat one fixed excitation, i.e. same or better
identification at a lower cost in fault-free flight?

## Candidates (all with the Step 1 change detector, threshold calibrated as before)
- fixed: afd_b1 (null space, b = 1) and afd_yaw (b = 1 + yaw pattern 1.5 N), as in Step 2b.
- sched_theory: from the best-case map (results/afd_envelope_crlb.txt, heading budget 0) the smallest
  b in {0.25, 0.5, 1, 2} whose worst CRLB after 2 s is <= 0.05; where none is (V < 4 m/s), b = 1 plus
  the yaw pattern (1.5 N). Airspeed in between grid points: the value of the next lower integer speed.
- sched_empirical: from Step 2b, at each grid speed the option among {rls_cd, b0.5, b1, b2, yaw} with
  the most identified faults (not lost); ties go to the one with the lower fault-free RMS tilt.
  Between grid speeds: the next lower grid speed.
The measured airspeed selects the setting at every step.

## Held-out test (nothing here was used to make the schedules)
V in {3, 5, 7, 9, 11} m/s; rotors 3 (rear) and 4 (front); eta in {0.6, 0.3, 0.0}; abrupt at 5 s;
plant noise seed 2. Fault-free seed 2 at each V for the cost.

## Success (decided now), for each schedule against fixed afd_b1
(i) identified faults (same definition as Step 2b) >= afd_b1's;
(ii) mean fault-free RMS tilt over the five speeds lower than afd_b1's;
(iii) mean peak tilt in fault runs not more than 10 % above afd_b1's.

## Outcome (3 Dec 2026, 23:55): results/afd_step3.txt
Schedules: theory = heading pattern below 4 m/s, b 2 at 4, b 1 at 5-6, b 0.5 at 7-9, b 0.25 from 10;
empirical (from Step 2b) = no excitation up to 7.9 m/s, b 1 at 8-9.9, b 0.5 from 10.
Held-out (30 faults, rotors 3 and 4, V 3/5/7/9/11, seed 2):
  afd_b1           26/30 identified (26 isolated), fault-free RMS tilt 0.0205 deg, peak tilt 3.04 deg
  afd_yaw          25/30 (25), 0.0216, 3.05  -> (i) FAIL (ii) FAIL (iii) pass
  sched_theory     23/30 (23), 0.0114, 3.09  -> (i) FAIL (ii) pass (iii) pass
  sched_empirical  26/30 (24), 0.0117, 2.89  -> (i) pass (ii) pass (iii) pass
The empirical schedule meets all three criteria; on isolation it is 24 against 26. The schedule built
from the best-case bound alone does not: it puts excitation where the closed loop gains nothing from it
and too little at 11 m/s (4/6). Limits: rotors 3 and 4 are the mirror images of 2 and 1 on a symmetric
aircraft, so the held-out set differs in speed and noise, not in physics; the cost saved is small in
absolute terms (0.02 -> 0.01 deg RMS tilt); one aircraft model, no wind, no sensor faults.

## Re-run 5 Dec 2026 with the basis-invariant excitation
afd_b1 24/30 (24 isolated), afd_yaw 27/30 (26) -> (i) pass (ii) FAIL
(iii) pass, sched_theory 22/30 (21) -> (i) FAIL, sched_empirical 26/30 (24) -> all pass; schedules unchanged.
