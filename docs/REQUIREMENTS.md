# SAUVC 2027 requirements → implementation (traceability)

Source: **SAUVC 2027 Rulebook, version 2027.3.2, last updated 30 October 2026**
(https://sauvc.org/rulebook/, source repository https://github.com/sauvc/rulebook,
read completely on 4 November 2026, including Figure 5 "Top & side views of the
Arena" and the Surfacing-Square diagram). Changes after 2027.2.1 (the version used
by v3.0): 2027.3.1 removed the "open" team category; 2027.3.2 only changed the web
stylesheet. No task, dimension or scoring rule changed. Earlier SAUVC editions were
not used where 2027.3.2 says something.

Column key — **Sim**: simulator feature; **Perc.**: perception; **Behaviour**: FSM /
planner; **HW**: hardware needed on the real vehicle; **ROS 2**: node / topic.
**A** marks an interpretation or assumption that the rulebook does not fix; every
one is a parameter (where it lives is given) and listed in RULES_COMPLIANCE.md.

## Arena and start

| Requirement (rule) | Sim | Perc. | Behaviour | HW | ROS 2 |
|---|---|---|---|---|---|
| 50 × 25 m pool, 28 m main arena, 1.28 → 2.0 m deep (Arena, Fig. 5) | original 24.7 × 15.7 m pool model kept (user's world), 1.4–1.6 m deep; distances along the travel axis follow Fig. 5 (**A**: compressed arena, LIMITATIONS) | — | pool bounds prior `pool_bounds` (**A**, autonomy.yaml) | — | `autonomy_planner` |
| Divers in the pool during games (Arena) | not simulated (**A**) | unknown obstacles only through cameras / optional sonar | planner keeps clearance from any mapped or sensed obstacle | — | `metric_localizer`, `autonomy_planner` |
| Start zone 140 × 140 cm on the surface; AUV placed at the surface; must submerge before leaving it; start manoeuvre only when completely submerged (Starting Zone, Length of a game) | spawn at the surface inside the zone, heading ±3° hand placement (`start_yaw_error_deg`) | depth sensor | `PREPARE → DIVE` holds position until depth is stable | pressure sensor | `autonomy_controller`, referee `start_rule_violation` |
| Only the starting zone may hold top-side comms; single tether (Communications) | `sim_topside_modem` (starting zone, latency/loss model) | — | order accepted only from the comms receiver | acoustic/optical modem pair | `comms_receiver`, `/comms/modem_rx` |

## Qualification (Qualification, Qualification Arena)

| Requirement | Sim | Perc. | Behaviour | HW | ROS 2 |
|---|---|---|---|---|---|
| Start touching the 1 m starting line on the wall | `QUAL_SPAWN` against the start wall (rotated hull kept clear) | — | — | — | `scenario.py` |
| Gate ~10 m from the start line, 150 cm wide, ~100 cm deep, hanging from the surface, orange markings | qualification gate model (posts, bottom bar, float line) | orange-post keypoints, sonar post pairs if a sonar is fitted | `Q_SEARCH_GATE → Q_ALIGN → Q_CROSS_1` | front camera | `metric_localizer` (gate_profile qualification) |
| Pass completely (back-most part crosses), U-turn, pass back; never surface, touch bottom, walls or gate | referee: back-most-point rule, contact/surfacing failure | — | `Q_UTURN → Q_REALIGN → Q_CROSS_2 → Q_DONE`, holds submerged | — | `evaluate_autonomy` |

## Tasks (final round)

| Requirement | Sim | Perc. | Behaviour | HW | ROS 2 |
|---|---|---|---|---|---|
| Navigation mandatory first; gate 150 × 150 cm, red/green striped posts, on a line parallel to the pool side ~12 m from the start zone, anywhere along it (Navigation) | gate at 11.75–12.95 m, lateral ±5.5 m, yaw ±0.12 rad; striped post meshes | 3-class detector + grey-world post colours; post keypoint PnP; normal limited to the pool axis ±15° (**A**: rule "parallel to the side", `arena_gate_normal_*`) | `SEARCH_GATE` (lawnmower + ±34° heading sweep) → `ALIGN_GATE` → `CROSS_GATE` (rear of hull 0.25 m past) | front camera | `three_camera_detector`, `metric_localizer`, `autonomy_planner` |
| Gate touch −2 (Penalties) | referee contact log | — | posts/bars are obstacles with their own uncertainty | — | `evaluate_autonomy` |
| Orange flare 150 cm × Ø15 cm, 4–8 m from the start side, before the gate; any contact = immediate abort (Navigation) | random in the 4–8 m band | detector + **size gate**: height above the floor contact > 1.17 m ⇒ orange whatever the colour reads (water turns orange towards red) | never contact-permitted; task flares are only taken beyond the gate plane (`arena_task_flares_beyond_gate`, **A**) | front camera | `metric_localizer`, `mission_fsm` |
| Target zone: green mat 8 × 2 m; 4 drums Ø60 × 30 cm on it, one blue, three red, pinger in a random red drum; order/pinger may change between attempts (Target Acquisition) | mat 2 m × 8 m, ±1.5 m lateral offset (Fig. 5: mat beside the start line), drums shuffled per seed | overhead rim circle fit (down camera), drum colour | `SELECT_DRUM` (acoustic + visual association) → `APPROACH_DRUM` → `ALIGN_DROP` → `DEPLOY_BALL` → `CONFIRM_DROP` | down camera, hydrophones, ball release | `acoustic_estimator`, `task_perception`, `manipulator_supervisor` |
| Pinger RJE ULB-362B/45 kHz (Target Acquisition) | 4-channel PCM at 192 kHz, 45 kHz ± 0.9 kHz per seed (manual: ±1 kHz), 9 ms pulse 1 ping/s, multipath, interferers, dropouts | Goertzel/FFT at 45 kHz, onset, phase bearing, SNR, confidence | drum posterior p ≥ 0.8, margin ≥ 0.35 | 4 piezo hydrophones + preamp/band-pass + STM32 ADC (ACOUSTICS_HARDWARE.md) | `hydrophone_driver` → `/acoustics/pcm` → `acoustic_estimator` |
| Ball 3.5–4.5 cm, ≤ 200 g, team-provided; first ball counts; blue 30, pinger red 50, other red 10 | payload ball Ø4 cm, 100 g in a caging claw | ball in claw / in drum (down camera) | drop confirmed only when the ball is SEEN in the drum | claw (servo) | `task_perception`, referee |
| Reacquisition: whole AUV leaves the target zone, picks up the same ball, holds it to the end (60) (Target Reacquisition) | referee checks all hull corners outside the mat, then the ball held 3 s and at the end | mat coverage under the hull (green), ball in drum | `LEAVE_ZONE → RETURN_TO_DRUM → ALIGN_GRASP → GRASP → VERIFY_POSSESSION`, retention monitor | claw + palm presence switch | `manipulator_supervisor` |
| Actuator may touch the inner drum while deploying/retrieving; outer drum or body = floor penalty (Penalties) | referee: claw links free, hull links penalised | — | drums contact-permitted only while over the selected drum (`over_drum`, `tool_in_drum`) | — | `autonomy_planner` |
| 3 flares (red, yellow, blue) 80 cm × Ø1.6 cm, golf ball on top, "anywhere within the main arena"; 20 each; +60 in the communicated order (Communication & Localization) | rods + tee + golf ball (physics), placed between gate and mat (Fig. 5 flare band; **A**) | water-relative colour model on the rod (docs/PERCEPTION.md); golf ball on rod (rod colour) | `FLARES/FLARE_SEARCH/APPROACH/BUMP/CONFIRM/RETREAT`; contact only after the golf ball was seen on top; success = ball no longer on top | front camera | `task_perception`, `mission_fsm` |
| Order given to the team after Navigation, communicated with the team's equipment; never preloaded (Communication & Localization) | `sim_topside_modem` releases the order only after the referee's navigation event | — | nearest-first without an order (no bonus claimed) | modem | `/mission/flare_order` |
| Surfacing ends the attempt (5); +20 inside the 2 × 2 m Surfacing Square without touching, after Navigation; square "next to the qualification gates", blue markers ~30 cm below (Surfacing) | square 5.5–8.5 m from the start wall beside the orange-flare band, 4.6–6.2 m to the side (Fig. 5; **A**: side known, `arena_surfacing_square_xy`) | blue-marker template fit (front), marker fix (up camera) | `GOTO_SQUARE → ALIGN_SQUARE → ASCEND_SQUARE`, else `SURFACE` clear of the frame | up camera (bonus only) | `task_perception`, referee |
| Abort through the Game Master; automatic abort after > 10 s or 5 wall/floor touches; retries restart with 0 points; 15 min game incl. retries (Aborting, Automatic Abort, Retries, Length of a game) | referee implements both abort rules | — | `/mission/abort`, `/mission/reset` (fresh attempt), time management (budget 840 s) | — | `autonomy_planner` services |
| Timing bonus (900 − run time) × 0.03 with Navigation + one other task (Timing Bonus) | referee from first thrust | — | time reserve to reach the square | — | referee |

## Vehicle (Specification of AUV)

| Requirement | Implementation / where checked | HW |
|---|---|---|
| Fit 140 × 100 × 100 cm; bonus < 70 × 50 × 50 cm (+10) | simulated hull 0.60 × 0.40 × 0.30 m (+ claw stowed below) | HARDWARE.md frame sized for the bonus |
| ≤ 52 kg; bonus < 42 kg (+10) | — | HARDWARE.md mass budget (~16–20 kg) |
| Self-contained power, no tether (calibration tether only at the pool edge, stationary) | — | 4S Li-ion/LiPo ≤ 16.8 V |
| ≤ 24 V DC | — | 4S battery (16.8 V max) |
| No leaks; shrouded propellers; gas ≤ 6 bar; lasers class ≤ 2 | — | leak probes → hub → e-stop; shrouded thrusters |
| Kill switch turning off the vehicle incl. thrusters, easy for a diver, bright colour, same as in the video | software side: hub ESTOP + `/mission/estop` latch; firmware never drives ESCs when the switch is open | magnetic/plunger kill switch cutting thruster power (HARDWARE.md, wiring) |
| Video 40–45 s, ≥ 20 s untethered: dive, straight, 180° clockwise turn, swim back; kill switch operated underwater; deadline 20 Dec 2026 AoE (Video Submission) | not a software task; the vehicle can fly it with `mode:=localization pattern:=line` | physical vehicle |

## Not specified by the rulebook (assumptions, all configurable)

* Pool water quality, lighting and camera behaviour → `water` profiles (pool / turbid / dim)
  with per-seed randomization (SIMULATOR.md).
* Pinger pulse length/repetition and tolerance → taken from the RJE manual (9 ms, 1 Hz, ±1 kHz).
* Floor lines aligned with the pool (heading correction) → `floor_heading_enabled`.
* Pool depth profile for the low-cost floor model → `floor_profile_*` (robot.yaml).
* Exact Surfacing-Square position, flare band, mat position → `arena_*` priors (autonomy.yaml),
  used only to direct searches; every object is found by perception.
