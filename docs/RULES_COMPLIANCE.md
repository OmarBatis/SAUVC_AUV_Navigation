# SAUVC rules: research record and compliance

## v4.0 update (rulebook v2027.4.1)

v4.0 re-read the rulebook at **version 2027.4.1** (updated 23 Nov 2026; https://sauvc.org/rulebook/,
https://github.com/sauvc/rulebook; accessed 27 Nov 2026) for **"The Arena" and Figure 5**: the
competition pool is a 50 × 25 m Olympic pool, 1.28 m deep at the shallow (qualification)
end for 1.8 m, sloping over 17.5 m to 2.0 m. The simulator now uses that pool
(`auv_autonomy/pool.py`, docs/XYZ_OCTAGON_V4.md §2); lateral positions read from the
not-to-scale drawing are marked as site-survey assumptions there. The task table below
was verified against 2027.3.2 and was **not re-verified line by line** for 2027.4.1:
re-read §9–§11 before the competition, in particular §10.4 (how and when the flare order
may be communicated, where the team's lamp and operator may be) and the vehicle size
criterion of §10.1 (the Octagon is 0.585 × 0.461 × ~0.49 m with the magnet and ball).


## Source

| Item | Value |
|---|---|
| Document | SAUVC Rulebook, https://sauvc.org/rulebook/ (source: https://github.com/sauvc/rulebook, `rulebook.md` + `img/`) |
| Year / version | 2027, version **2027.3.2**, "last updated 30 October 2026" |
| Accessed | 4 November 2026: complete text, Figure 5 (arena top/side views, `img/arena-2027.png`) and the Surfacing-Square diagram. v3.0 used 2027.2.1 (26 Oct 2026); the changes since then are the removal of the "open" team category (2027.3.1) and a stylesheet change (2027.3.2): no task, dimension or scoring change |
| Sections used | §3 (run time, game length), §7 (qualification task), §8 (arena), §8.1 (qualification gate), §8.2 (starting zone), §9.1–§9.9 (final-round tasks, aborts, timing bonus, penalties), §10.1–§10.4 (vehicle, power/tether, kill switch, communication), §11.3–§11.4 (start, abort), §15 (dimension tolerance) |
| Pinger datasheet | RJE ULB-362/ULB-362PL manual, https://www.rjeint.com/wp-content/uploads/2017/01/ULB-362-ULB-362PL-Manual.pdf (accessed 28 October 2026) |

Quotes below are paraphrased from the rulebook text; numbers are exactly as written.

## Verified dimensions and signals

| Object | Rulebook | Simulator (`auv_autonomy/scenario.py`) |
|---|---|---|
| Navigation gate | 150 cm wide, 150 cm tall, ~12 m from the starting zone (§9.1) | 1.50 m clear opening (post centres 1.542 m, 4.2 cm posts), 1.50 m tall, 11.75–12.95 m from the start wall |
| Orange flare | 150 cm tall, ~15 cm diameter, zone 4–8 m "from side of the arena", before the gate; contact = immediate abort (§9.1) | 1.50 m × Ø0.15 m, 4–8 m from the start-side wall, before the gate |
| Target zone | green mat 8 m × 2 m (§9.2) | 8 × 2 m mat (visual only), small random offset/yaw |
| Drums | four, Ø60 cm, 30 cm deep; one blue, the rest red; pinger in one red drum; all random (§9.2) | four level drums Ø0.60 × 0.30 m with accessible interior (floor + 24 wall staves), 1 blue / 3 red, pinger drum random |
| Team ball | 3.5–4.5 cm diameter, ≤ 200 g in air, team provided (§9.2) | Ø4.0 cm, 100 g, magenta (calibratable colour) |
| Task flares | red, yellow, blue; 80 cm tall, ~1.6 cm diameter, standard golf ball on top, anywhere in the main arena (§9.4) | 0.80 m × Ø0.016 m rods, 4.27 cm / 45.9 g golf balls resting on a tee, ≥ 1.6 m apart in the band between gate and mat |
| Surfacing Square | 200 × 200 cm PVC frame floating at the surface "next to the qualification gates", blue markers ~30 cm below (§9.5); Fig. 5: at the end of the main arena next to the qualification strip, beside the orange-flare band (~5.6–8.3 m from the start side) | 2 × 2 m frame (Ø5 cm tube) at the surface, 8 blue markers 0.30 m below, 5.5–8.5 m from the start wall, 4.6–6.2 m to the side (see interpretations) |
| Qualification gate | 150 cm wide, ~100 cm deep, hanging from the surface, orange markings port/starboard, ~10 m from the starting line (§8.1) | 1.50 m wide, 1.00 m deep: orange posts + bottom bar + float line, 10.0 m from the start wall |
| Starting zone | 140 × 140 cm marked on the surface; AUV placed AT the surface, must submerge autonomously before leaving (§8.2, §11.3) | spawn with the hull top 3 cm below the surface; the referee checks the 1.4 m zone rule |
| Pinger | RJE ULB-362B/45 kHz (§9.2) | 45 kHz ± 0.9 kHz per layout (manual: ±1 kHz), 9 ms pulse, 1 ping/s (manual: pulse ≥ 9 ms, 1 ping/s, ≥ 160.5 dB re 1 µPa @ 1 m, 80 % sphere, case Ø3.3 × 10 cm) |
| Tolerance | ±5 % on field dimensions (§15) | — |

## Requirements to implementation

Status: **sim** = implemented and exercised in the native Gazebo simulation (see
docs/VALIDATION.md for the numbers); **unit** = implemented and covered by unit
tests only; **doc** = procedural/hardware item documented, not software.

| Rule | Requirement | Implementation | Status |
|---|---|---|---|
| §7 / §8.1 | Qualification: start at the 1 m starting-line wall, pass completely through the hanging gate, U-turn, pass back; a pass counts when the back-most part crosses; never surface/touch bottom, walls or gate | profile `qualification`: FSM `Q_SEARCH_GATE → Q_ALIGN → Q_CROSS_1 → Q_UTURN → Q_REALIGN → Q_CROSS_2 → Q_DONE` (holds submerged, never surfaces); gate from orange post keypoints or sonar post pairs; referee scores 1 / 2 points with the back-most-point rule and fails on any gate/wall/bottom contact or surfacing | sim |
| §8.2 / §11.3 | Placed at the surface; submerge autonomously before leaving the starting zone; start manoeuvre only when fully submerged | FSM `PREPARE → DIVE` holds position until the target depth is reached and stable (1 s); referee flags `start_rule_violation` if the 1.4 m zone is left before submerging | sim |
| §9.1 | Navigation: pass through the gate (15 pts); gate touch −2 (no fail) | FSM `SEARCH_GATE → ALIGN_GATE → CROSS_GATE`; crossing requires the rear of the hull 0.25 m past the gate plane; posts/bars are obstacles with their own (relative) uncertainty; referee checks whole-hull passage between the posts | sim |
| §9.1 | Orange flare contact aborts the attempt | orange flare is never contact-permitted (planner `semantic_obstacles`); referee ends the attempt on contact | sim / unit |
| §9.2 | Acquisition: drop the team ball in a drum (blue 30, pinger red 50, other red 10); only the first ball counts | acoustic + visual drum selection (`acoustics.BearingAssociation`, FSM `SELECT_DRUM`), staged overhead visual servo (`ALIGN_DROP`), claw deployment with release confirmed by finger + palm-switch feedback (`DEPLOY_BALL`), deposit confirmed only if the ball is SEEN inside the drum (`CONFIRM_DROP`); referee scores the first released ball once at rest inside a drum | sim |
| §9.3 | Reacquisition: every part of the AUV leaves the target zone, then picks up the dropped ball and holds it to the end (60 pts) | `LEAVE_ZONE` (whole inflated footprint outside the estimated mat, + green coverage check), `RETURN_TO_DRUM → ALIGN_GRASP → GRASP → VERIFY_POSSESSION`, retention monitor (`RECOVER_LOST_BALL`); referee requires zone exit (all corners), then the ball physically held (enclosed by the closed cage, or the grasp constraint engaged) for 3 s after the exit and still held at the end | sim |
| §9.4 | Flares: 20 pts per golf ball dropped by contact/proximity; +60 for all three in the communicated order | flare order received from the comms receiver only (never preloaded); FSM `FLARES/FLARE_SEARCH/APPROACH/BUMP/CONFIRM/RETREAT` (search covers the whole pool width; uncoloured flare tracks are identified by the golf ball's rod colour before contact); success only when the golf ball is no longer seen on top; without an order the plan is nearest-first and no order bonus is claimed; referee scores physically fallen golf balls and the order bonus | sim |
| §9.4 / §10.4 | Order given to the team after Navigation; team communicates with its own equipment; untethered comms allowed; top-side equipment in the starting zone (single tether allowed) | `comms.py` frame `$SAUVC,ORDER,R-B-Y*hh` (XOR checksum), `comms_receiver` (validation, two-frame replacement), `sim_topside_modem` (released only after the referee's navigation event; loss/corruption/latency model), `send_flare_order` operator tool; hardware modem driver = external | sim |
| §9.5 | Surfacing ends the attempt (5 pts); +20 inside the Surfacing Square without touching (needs Navigation); breaching the surface at any point ends the attempt | FSM `GOTO_SQUARE → ALIGN_SQUARE` (front-camera template fit, then an up-camera marker fix under a mid-side marker, then the centre within 1.6 m of odometry) `→ ASCEND_SQUARE` (stays ≥ 0.5 m from the frame), otherwise `SURFACE` at a point clear of the frame (side-steps if the ascent is blocked); depth controller never commands ascent above 0 m before; referee: surfacing only after the vehicle was submerged, bonus if all hull corners are inside and no frame contact in the last 10 s | sim |
| §9.6 / §11.4 | Retry from the starting zone with 0 points; abort through the Game Master | services `/mission/abort`, `/mission/stop`, `/mission/reset` (+ `/mission/start`), `/mission/estop`; a fresh attempt re-creates the FSM | unit |
| §9.7 | Automatic abort after > 10 s cumulative or 5 discrete wall/floor touches | walls are planner priors inflated by localization σ, sonar returns are obstacles; referee implements both abort conditions | sim / unit |
| §9.8 | Timing bonus (900 − RUN_TIME) × 0.03 with Navigation + ≥ 1 other task | FSM time management keeps a reserve to reach the square (distance/0.30 m/s + 60 s) and surfaces with < 25 s left; referee computes the bonus from the first thrust | sim |
| §9.9 | Gate touch −2; floor/wall −5; actuator touching the inner drum while deploying/retrieving is free; outer drum / vehicle body = floor penalty | planner keeps the hull rectangle + 0.12 m margin clear; drums are exempt only for the selected drum and only while the lowest vehicle point is above the rim (`over_drum`) or the tool is inside it (`tool_in_drum`); referee: hull–drum contacts count as floor touches, claw–drum contacts do not | sim |
| §10.1 | Fit 140 × 100 × 100 cm; ≤ 52 kg (bonuses below 70 × 50 × 50 cm and 42 kg) | simulated vehicle 0.60 × 0.40 × 0.30 m hull + 0.23 m stowed claw below the hull; mass is a property of the real vehicle | doc |
| §10.2 / §10.3 | No tether; ≤ 24 V; kill switch turning off all propulsion, same as in the video; ≤ 6 bar gas | software e-stop topic `/mission/estop` latches zero thrust in the controller and holds the claw; the physical kill switch is hardware (docs/HARDWARE_INTERFACE.md) | doc |

## Interpretations and conflicts

1. **Gate width.** "150 cm wide" is implemented as the clear opening between the
   posts (post centres 1.542 m). If the judges measure outer width, the
   opening is 4 cm smaller; the planner inflates posts by their measured
   uncertainty, so the crossing logic does not depend on this choice.
2. **Orange flare zone "4 m–8 m from side of the arena".** Figure 5 (available
   since this revision) shows the band 4–8 m from the starting-zone side, across
   the main arena, before the gate line — as implemented. The planner never
   assumes the zone for avoidance (the flare is avoided from perception); the FSM
   uses "before the gate" only to refuse flare-coloured tracks as task flares
   (`arena_task_flares_beyond_gate`).
3. **Qualification gate "any of the 3 sides".** The description mentions orange
   markings on two sides and a gate hanging from the surface; the model therefore
   has two posts and a bottom bar (the three sides) plus a float line at the
   surface. All four touch the referee's failure test.
4. **Surfacing Square "next to the qualification gates".** Figure 5 puts it at
   the end of the 28 m main arena that borders the 10 m qualification strip,
   ~5.6–8.3 m from the starting-zone side (beside the orange-flare band), far to
   the side of the starting zone. The simulated pool is the ORIGINAL 25 m × 16 m
   model (kept unchanged at the user's request; its long axis is the travel
   direction), so "far to the side" becomes "near a side wall": 5.5–8.5 m from
   the start wall, 4.6–6.2 m to the side, ≥ 2.4 m from the orange flare. v3.0
   placed it 2.2–3.2 m from the start wall (the diagram was not available then).
   Only the prior region is known to the vehicle (`arena_surfacing_square_xy`);
   it searches for the markers.
5. **Pool size and depth.** Rulebook: 50 m × 25 m, 1.28 m deep at the
   qualification gate to 2 m in the main arena. Simulator: the original
   25 m × 16 m pool, 1.0–1.6 m deep. Distances that matter for the tasks (gate at
   ~12 m, task objects beyond the gate, prop sizes) follow the rulebook; the arena
   is compressed along its length.
6. **Ball drop "only the first ball counts".** One ball is carried; the referee
   scores the first release event only.
7. **Drum contacts.** The referee cannot see contact points (it receives link
   names): claw links touching a drum are treated as actuator contacts (free),
   hull contacts as floor touches. Real judging distinguishes inner/outer drum
   surfaces.
8. **Flare dropped by "proximity".** Only physical dislodging is simulated
   (golf ball falling > 0.10 m below its rest height).
9. **Timing.** RUN_TIME starts when the vehicle first moves under its own thrust
   (> 3 cm/s or > 10 cm from the spawn pose), which includes the dive.

10. **Task-flare region.** The text says the coloured flares "could be located
    anywhere within the main arena"; Figure 5 draws them in a band between the
    gate line and the target zone. The simulator uses that band; the FSM takes a
    flare only beyond the gate plane (configurable, `arena_task_flares_beyond_gate:
    false` = anywhere) because underwater an orange rod can read red and the
    orange flare aborts the attempt.
11. **Gate orientation.** "Anywhere on a horizontal line, parallel to the side of
    the swimming pool": the gate normal is taken along the pool axis within ±15°
    (`arena_gate_normal_tolerance_deg`); the simulator rotates the gate ±7°.
12. **Divers** are in the pool during games; they are not simulated.
13. **Video (new in 2027):** 40–45 s, ≥ 20 s untethered, dive / straight / 180°
    clockwise turn / swim back, kill switch operated underwater, deadline 23:59
    20 Dec 2026 AoE. This is a team deliverable; `mode:=localization pattern:=line`
    flies a straight out-and-back on the vehicle's own odometry.
