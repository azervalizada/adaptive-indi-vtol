# AFD Step 8: literature check (4 Dec 2026, night; quick web search, not a systematic review)

Read from search results and abstracts only (none read in full). DOIs as given by the publishers'
pages; Crossref was not reachable from this session, so they are not independently resolved.

## Claims in GPT's comment of 4 Dec
- "2023 quadplane study, wind and actuator fault with an unknown-input observer in transition": exists.
  Zyadat, Horri, Innocente, Statheros, Sensors 23(4) 1954 (2023), doi 10.3390/s23041954. Linearised
  longitudinal quadplane model, Dryden gusts, UIO for wind, extended to elevator faults. Observer-based
  rejection, not rotor-effectiveness identification.
- "quadrotor actuator degradation with horizontal wind": exists. Baldini, Felicetti, Freddi, Monteriu,
  Sensors 23(10) 4907 (2023), doi 10.3390/s23104907. Variable-pitch quadrotor; one disturbance observer
  handles faults and an almost horizontal wind.
- "2026 UAV study with ramp rotor degradation": not found in this search; unverified.

## Directly relevant to what Steps 1-7 found
- Change detection / fast loss-of-effectiveness detection: Strack van Schijndel, Sun, de Visser, ICUAS
  2023, doi 10.1109/ICUAS57906.2023.10156464 - Kalman estimate of per-rotor effectiveness from RPM, gyro
  and accelerometer plus a hypothesis test; real propeller ejections detected in 30-130 ms (MSc thesis
  2019). Our Step 1 detector is a simpler relative of this; theirs uses RPM, which our plant does not let
  see the fault (the fault scales thrust at a given RPM).
- Forgetting instead of resets: TU Delft adaptive INDI work uses variable-forgetting-factor RLS for the
  onboard model (e.g. Ul Haq, Atmaca, van Kampen, AIAA 2026-1744, doi 10.2514/6.2026-1744, flying wing).
  Variable forgetting is the standard alternative to our covariance reset and was not compared.
- Closed-loop identification bias (Step 5's mechanism) is textbook: Tischler & Remple, Aircraft and
  Rotorcraft System Identification, ch. 8 (feedback correlates the excitation with the output noise);
  RLS with feedback is biased, instrumental variables restore consistency (e.g. Gilson & Van den Hof
  2005; recent: using the injected excitation as the instrument, arXiv 2605.24393). Turbulence can also
  be reconstructed and used as a measured input (Grauer, NASA, 20200003206).
- Lock-in / null-space excitation in hover: Lovas, Drones 10(5) 395 (2026), doi 10.3390/drones10050395.
- Null-space-based adaptive identification for fault detection on many-rotor vehicles: Phan group
  (UPenn), NSF PAR 10609863; Lian et al. IROS 2024 (VTOL, ailerons mask rotor faults).
- Optimal auxiliary inputs for aircraft active fault detection: Sun, Motchon, Li, Xiang, IEEE TAES 2026.

## What is left as a possible contribution (to be checked properly before writing)
Not new on their own: change detection with covariance reset, forgetting, null-space excitation,
excitation scheduling by flight condition, ramp faults, wind with faults.
Possibly new as a combination, specific to a quadplane with INDI: (1) the airspeed map of where the
information comes from (fault transient at low speed for abrupt faults only, excitation at high speed);
(2) the finding that estimation-based identification in this loop is biased by gusts through the
closed-loop correlation, and whether the excitation used as an instrument removes it. (2) would need a
new estimator (IV / lock-in) and a proper search of the INDI adaptive-control literature first.
