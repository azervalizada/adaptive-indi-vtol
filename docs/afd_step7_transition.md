# AFD Step 7: faults during the forward transition (written 4 Dec 2026, 00:35, before any run)

> Note added 5 Dec 2026 after review 3 (C2): clock times written in this file were estimates made while working and some
> contradict the git commit times; the commit history is the record. For Steps 1-4 the protocol and its results were
> committed together, so the order of writing and running is not verifiable from git.


Question: in the manoeuvre the paper's Section 9 studies (hover -> 16 m/s at 2 m/s^2), does the
airspeed schedule with change detection identify a fault that happens during the acceleration, and
does it cost the aircraft anything? This is where the schedule actually switches (off below 8 m/s,
b 1 at 8-10, b 0.5 above), and where the airspeed changes continuously, which the detector, calibrated
in steady flight, has not seen.

## Runs
Controllers: rls_paper (the paper's RLS, no detector), rls_cd, afd_b1, sched_empirical; Step 4 thresholds.
Faults: rotor 1 / 2, eta 0.3 / 0, abrupt or ramp over 4 s, at reference speed V_f in {0, 2, ..., 12} m/s;
plus one nominal transition without a fault. Metrics of the paper's Stage 4 (completed = recovered and
within 1 m/s of 16 m/s at the end) plus detection and isolation 2 s after the fault is fully developed.

## Criteria (decided now), for sched_empirical
(T1) nominal transition: no alarm after 3 s and every estimate within 0.2 of 1;
(T2) completed transitions >= rls_paper's;
(T3) isolated faults > rls_paper's.
Step 6 (ramp + wind) was moved after this step because Step 5's smoke test already showed the
detector reacting to wind; Step 6 then needs Step 5's diagnosis first.

## Outcome (4 Dec 2026, 00:45): all three criteria pass. results/afd_step7.txt, results/afd_step7.csv
(T1) nominal transition: no alarm; largest estimate deviation 0.12 (afd_b1 without schedule: 0.43): pass.
(T2) completed transitions: 51 of 56 for every controller (2 lost, at fault speeds 0 and 2 m/s): pass.
(T3) isolated 2 s after the fault is fully developed: sched_empirical 52 of 56, afd_b1 52, rls_cd 20,
     the paper's RLS 17: pass.
Why it works even for faults at 0-4 m/s: at 2 m/s^2 the aircraft passes 8 m/s within 2-4 s of the fault,
so the schedule switches the excitation on while the fault is still being learned; together with the
reset this turns the paper's "outrun the fault" into "outrun it and identify it". Limits: calm air only
(Step 5 shows that gusts and turbulence bias the estimate), one acceleration, rotors 1 and 2.
Step 6 (ramp + wind) was not run, see Step 5.

## Re-run 5 Dec 2026 with the basis-invariant excitation
sched_empirical isolates 51 of 56 (first run 52); all criteria pass.
