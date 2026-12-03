# AFD Step 7: faults during the forward transition (written 4 Dec 2026, 00:35, before any run)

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
