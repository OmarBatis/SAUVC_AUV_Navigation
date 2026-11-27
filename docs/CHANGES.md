# Changes v4.0.5 → v4.0.6 (gate detected, but the vehicle went left and right and never crossed)

* **Cause (team screenshots at 160 s and 205 s):** the detector boxes arrived, but few became a
  3-D gate: grey-world floods the gate box with false red (keypoints fail; the raw frame works),
  and closer or higher up the gate's feet leave the 300 px image (4-point fit 5.4 px off, limit
  4). With one or two fits the tracker made a tentative gate track that swallowed the boxes
  without counting them, so the gate was never confirmed (3 sightings) and the search kept
  sweeping +-4 m past it; once confirmed, ALIGN_GATE's re-look moved on every 4 s although the
  crossing on the remembered gate needed 6 s aligned - left, centre, right, until the timeouts.
* **Perception:** `geometry.gate_pose_from_tops` - the pose from the two post tops (on the
  horizontal top bar, 1.54 m apart, gravity known) when the feet are cut off; the localizer uses
  it for cut boxes and rejected 4-point fits (`gate_post_tops`, accepted by planner and FSM).
  `gate_keypoints` falls back to contrast with the water beside each post when the HSV bands miss
  it, and includes the black end bands. Boxes matching a fitted gate count as sightings (no new
  position or time). Every 5 s with gate boxes the localizer publishes on `/mission/fsm`
  "gate fits (5 s): N boxes -> P 4-point, T post-tops, B box only ...; failures: ..." - the
  reason is in your fsm log.
* **Mission:** the search parks in front of any seen but unconfirmed gate; ALIGN_GATE stays aligned
  through the crossing wait (no left/right), holds 3 m until at the opening depth (feet in view),
  and the gate phase may take 5 min (SEARCH_GATE 300 s, 4 ALIGN retries) before giving up.
* **Headless simulator:** `--detector-rate` (Gazebo `ci`: ~3 Hz front camera), `--gate-pnp-fail`
  (share of boxes without a fit), post-tops fits when the feet leave the image; the gate is
  measured at its true height (crossing depth 1.05 m as in Gazebo).

# Changes v4.0.4 → v4.0.5 (the gate was never detected in the new pool)

* **Cause:** the learned detector (`shape3_from_best4`, trained on real pool footage) scores the
  simulated gate in the dark, blue, grainy 400 × 300 frames of the 50 m competition pool at 0.01
  (threshold 0.3); a real 2022 gate photo scores 0.91, and in the old small pool the simulated
  gate scored ~0.9. Without a box, the localizer never fitted the gate and the mission never got
  a gate pose ("0 objects" in the detector window).
* **Fix:** gate proposals from the striped posts themselves (`object_detection/gate_colour.py`,
  front and back cameras, added when the learned detector has no box there); the localizer's
  structural PnP still validates every box, now also on the raw camera frame when the
  white-balanced one fails. Unvalidated gate boxes steer the search only near the gate line.
* Tests: `tests_autonomy/test_gate_colour.py` (synthetic dark-water gates at three sizes and the
  image edge, look-alikes: red + yellow rods, one post, posts of different heights, the pipeline
  with an empty learned detector).

# Changes v4.0.3 → v4.0.4 (gate: find it fast, never lose it; faster tasks)

* **Gate search** (`SEARCH_GATE`): camera square to the gate line (a pose needs both posts and
  the whole gate inside the image); a dash straight toward the line, then sideways sweep legs
  (+4 m on the drawn side, -4 m, then +-7, +-10 ...) on a look line 3 m before the line prior and
  at least 1 m beyond the orange-flare zone. v4.0.3 swept on a line INSIDE the orange zone with a
  moving goal that skipped obstacle routing (an orange-flare contact = abort in a headless run).
  Unvalidated gate boxes (too far for the post colours) pull the search in front of them.
  New priors: `arena_orange_zone_x`, `arena_gate_hint_y` (the gate's sideways offset seen from
  the deck before the run: the dash goes straight there), `arena_gate_search_first_side`.
* **Never losing the gate:** one remembered gate, refined by every validated pose within 2 m
  whatever the tracker id (v4.0.3 ignored a re-initialised track more than 0.5 m from the first
  long-range estimate); a single far detection never replaces it; `ALIGN_GATE` keeps the camera on
  the gate centre while moving onto its centre line; with no fix while looking at it, it looks
  again from 3.4 m and +-1.3 m to the side instead of the old 70 s wait and full search restart
  (a timeout now searches around the remembered gate).
* **Crossing without stop-and-go:** it starts anywhere 1.4-3.8 m in front of the gate once on its
  centre line (+-0.22 m), facing it, at the opening depth, with a fix < 3 s old; 0.40 m/s through.
* **Faster tasks:** the Surfacing Square is approached at cruise speed until 1.2 m (v4.0.3: 5-8 m
  at precision speed, ~60 s) and centred to 0.20 m (0.61 m still clears the frame); the mat exit
  at 0.30 m/s; the flare band is first searched with one continuous nose-first pass along its
  centre line (viewpoint tour only if that misses the flare). Headless mean mission time 491 s ->
  386 s with the harder gate camera model below.
* **Headless simulator:** realistic gate camera (both posts in the image, viewing angle, range,
  detection probability, range bias, tracker re-initialisation, boxes without a pose beyond the
  pose range); `--gate-range`, `--gate-flaky` (2-8 s detector blackouts); gate timing per run.

# Changes v4.0.2 → v4.0.3 (team feedback on the Gazebo runs)

* **Task order (rulebook 2027.4.1, Tasks):** after the drop the vehicle always leaves the mat,
  returns and picks the ball up again (it used to skip the reacquisition when the down camera
  had not seen the ball in the drum); the flares start only after the flare order has been
  received over the lamp (LISTEN_ORDER waits at 16 m, then 9 m from the lamp; `listen_time`,
  120 s per point with `comms_mode:=manual`, where YOU switch the lamp with
  `ros2 run auv_autonomy send_flare_order R-B-Y`). ALIGN_GRASP gives up after 30 s without
  seeing the ball.
* **Payload ball back to magenta** (v4.0 had made it steel grey, which the down camera's
  magenta detector cannot see - the cause of the unconfirmed drop and the skipped pickup).
  Paint / coat the real steel ball a distinct colour and refit the HSV range.
* **Straight motion:** on cruise transits longer than 2.5 m the vehicle faces the direction it
  travels (route 2 m ahead) and turns out heading errors nearly in place before driving
  (`face_travel`, `face_travel_distance`); the gate search goes straight toward the middle
  of the gate line first and no longer sweeps its heading.
* **Competition pool (2022 aerial photo + Figure 5):** 8 lane lines 2.5 m apart (outer ones
  3.75 m from the long walls), lighter aqua tiles, lane targets on the end walls, pool deck;
  the three flares are placed in the Figure 5 flare band (14.4-19.3 m from the starting-zone
  wall: the figure is not to scale, read with the scale anchored at its ~12 m gate line so
  the drawn gap behind the gate line is kept) around the three drawn spots, and the
  vehicle's flare-band prior follows. A flare level with the gate line but more than 2.25 m
  to the side of the gate is now accepted as a task flare (before: ignored within 0.5 m of
  the gate plane, which hid a flare in one headless run).
* **Headless simulator:** `--operator-delay S` models `comms_mode:=manual` (you switch the
  lamp S seconds after the vehicle starts listening) and every run checks the task order
  (drop -> leave the mat -> pick up -> listen -> lamp -> flares); the mat-exit referee now
  uses the true mat.

# Changes v4.0 → v4.0.2 (first Gazebo runs on the team PC)

* **Robot colours:** the merged body is now COLLADA (`meshes/sim/octagon_body.dae`, CAD colours,
  transparent acrylic, 308k triangles with full-detail thrusters) — OBJ `.mtl` materials
  render white on Gazebo Harmonic. `scripts/obj_to_collada.py` converts;
  `build_octagon_sim_mesh.py` calls it and has per-category triangle budgets.
* **Pool textures:** one OBJ per texture + SDF PBR `albedo_map` (the way the original pool
  model is textured); blue 40 % water surface as in the original simulator.
* **Straight motion:** the controller rotates the held planner command and its ramped
  velocity by the measured yaw change at the loop rate (`yaw_compensation`), so turning
  while moving (gate-search heading sweep, alignment turns) no longer bends the path.
  Note: a white, textureless floor (the pool before this fix) gives the down camera nothing
  to track, which also makes the estimated position drift.
* **Gate:** alignment point 2.2 m before the gate (whole gate in view up to the crossing,
  fresh fixes instead of a blind wait), lateral tolerance 0.18 m (the crossing converges on
  the centre line).
* **Scripts:** the four build / run / test / setup scripts that were missing from the v4.0 zip.

# Changes v3.1.2 → v4.0 (XYZ Octagon, SAUVC 2027 pool)

Details and assumptions: [XYZ_OCTAGON_V4.md](XYZ_OCTAGON_V4.md).

* **Robot:** new package `xyz_octagon_1_line_assembly` (CAD export, RViz display launch,
  merged simulation mesh, `config/octagon_geometry.yaml`); `urdf/auv_octagon.urdf.xacro`
  replaces the v3 robot in every launch; `vehicle.py` holds the Octagon geometry (hull
  0.585 × 0.461 m, rope exit, magnet, mounts) and the defaults `MAGNETIC_GRIPPER`,
  `HAS_FINGERS = False`, `ROPE_WINCH`; every node defaults to them.
* **Pool:** `pool.py` (venue model), `scripts/generate_pool_model.py` →
  `models/sauvc_pool_2027(_plain)`, `worlds/sauvc_2027.world`; `scenario.py` lays the props
  out on the 2027 venue (qualification in a shallow-end lane, passed in −y); start-frame
  priors in `autonomy.yaml` generated from the venue; floor prior along the pool length
  (`floor_profile_axis: y`); `write_world` keeps exactly one pool.
* **Eight thrusters:** allocation over all six axes (two saturation groups), roll hold,
  8 hub channels (firmware, Python model, bridge), `thrusters.yaml` from the CAD.
* **Hydrophones:** two-element `detect_tdoa`, `ConeAssociation`, `ConeMap`; capture firmware
  `CAP_CHANNELS 2`; `acoustics.yaml` / sim sensors with the pair and pool walls.
* **Green lamp:** `optical_comms.py`, `green_light_receiver` (top-5 green-excess sample:
  decodes at 16–20 m in the simulated optics), `sim_topside_light`, lamp rendering in
  `water_effects`, `firmware/topside_green_light`, `scripts/topside_lamp.py`.
* **Winch:** hub `WINCH` frame + step generator (rope frozen, magnet kept on ESTOP /
  FAILSAFE), winch fields in STATUS, `stm32_bridge` winch topics; FSM works from the
  rim-viewing height with the rope (`_work_depth`, 1.5 s pendulum settling, pickup payout
  checked against the 0.80 m travel); the controller counts a held ball in its floor
  clearance (`/claw/presence`).
* **Mission:** `LISTEN_ORDER` (lamp within 16 m, then 9 m, bounded), `task_order`, flare
  coverage over the 2027 flare band, time reserve from the cruise speed, cruise 0.45 m/s.
* **Tools / checks:** `scripts/headless_mission.py`; `check_autonomy.py` expands the xacro
  and checks camera, hydrophone and winch transforms and the lamp frame table;
  `check_ros_runtime.py`, VO / colour dataset scripts use the Octagon.
* **Tests:** v3 claw tests run with an explicit v3 / hybrid configuration; new
  `tests_autonomy/test_octagon_systems.py`; 2027-pool versions of the layout, referee,
  wall-prior and floor tests; lamp → camera → decoder → `/comms/modem_rx` contract test.

# Changes v3.1.1 → v3.1.2

## V3 robot and live detections

* The simulation loads the supplied V3 mesh and takes its camera positions from
  the expanded URDF. It includes the guided magnetic winch and physical ball
  drop and retrieval.
* The normal launch starts Gazebo, RViz and three OpenCV camera previews. RViz
  subscribes to the front, rear and down annotations, which join each YOLO result
  to the same-stamp source frame.
* The water-contrast classifier remains the simulator default and is used by the
  detector launch and video script. Colour confirmation uses two distinct frames.
  The track window covers the slower secondary-camera schedule.
* When the front or rear camera has no coloured flare proposal in simulated
  water, a white-balanced YOLO pass can recover a weak blue rod. The original
  image must support blue in the water-contrast model on two frames before the
  additional box is published.
* Automatic graphics selection uses Mesa software rendering on WSL. Native
  rendering is selectable with `graphics:=native`.

## Colour classifier and evaluation

* **Colour after YOLO replaced** (`colour_method: water_contrast`, default in the simulation and
  robot launches, the detector and task perception; `object_detection/colour.py`:
  `water_evidence`, `WaterColourModel`). Measured first on labelled simulator views with the real
  YOLO boxes (docs/VALIDATION.md §4.4): the v3.1 hue votes on the grey-world frame gave a wrong
  colour to 8.7 % of 8776 held-out task-object boxes (12 % in water; yellow flares read orange,
  the orange flare read red). The new step compares the object with the water beside it in
  linear RGB on the raw frame (ratios cancel gain, exposure and white balance), decides with
  Gaussian class models fitted on simulator layouts 101–104 and answers "unknown" (with a
  reason) when the posterior is < 0.95, the contrast is weak, a flare box is < 12 % of the image
  height or at the image edge, or a flare shows black paint bands (gate posts). Held-out layouts
  201–204: 0.08 % wrong (7), 15.8 % unknown, 84.1 % right; within 2 m in water 97 % right and none
  wrong. Not zero, and simulator-fitted: refit it for a real pool (docs/CALIBRATION.md §4).
  `colour_method:=hue_ranges` restores v3.1. Models: `config/colour_model.json` (water) and
  `config/colour_model_no_water.json` (selected by `simulation.launch.py` for `water:=clear`).
  New launch arguments `colour_method`, `colour_model` (simulation, robot, hardware launches;
  the original `yolo_detector_node` also accepts them, default unchanged). The detector logs which
  data its colour model was fitted on.
* Golf-ball rod colour (task perception) uses the same model on the raw frame: held-out rods in
  water, yellow 356 right / 0 wrong (v3.1: 2 / 52), blue 368 / 8 (v3.1: 48 / 32), red 402 / 0.
* Tools: `scripts/collect_colour_samples.py` (labelled detections from pool clips),
  `scripts/fit_colour_model.py`, `scripts/check_colour_model.py` (right / unknown / wrong on clips
  not used for fitting); `scripts/colour_dataset/` (the labelled simulator dataset and the
  evaluation of §4.4). Tests: `detector_update_tests/test_water_colour.py` (sub-pixel rods keep
  their colour sign, edge boxes, the orange flare's seam, 53 held-out views with the shipped
  models, a gate post seen up close, the check script).
* `scripts/show_detections.py`: draws the object detector's boxes (shape | colour | confidence)
  on the exact camera frame each result came from and republishes them on
  `/perception/detection_image/{front,back,down}` for `rqt_image_view` (`--window` for OpenCV
  windows). Reads topics only. Checked on a running simulation (seed 1007, `camera_profile:=ci`):
  245 front and 105 down pictures in 5 min; test `test_boxes_from_the_detector_result_are_drawn_and_bad_records_skipped`.
  README §2: how to watch the cameras, the detections and the task-perception overlays.

# Changes v3.1 → v3.1.1

Found by the first full-mission check of the v3.1 package (mission run int24); the simulated claw fix
was verified in mission run int25 (docs/VALIDATION.md §4.1), the FSM changes below by unit tests only
(int25 ran the v3.1 FSM). The v3.1 zip of 8 Nov 10:38 has the simulated claw defect; use v3.1.1.

* Surfacing (found in mission run int25): after ALIGN_SQUARE timed out, SURFACE planned its ascent
  point just outside the square frame, toward the side wall; the wall prior, inflated by 1.5 m of
  odometry drift, blocked the way, the vehicle crept toward the point for 120 s at 0.75 m depth and the
  attempt ended submerged (no surfacing points). A surfacing point not reached within 30 s
  (`SURFACE_REACH_TIME`) is now given up and the vehicle ascends where it is; the existing overhead check
  (no rise for 8 s → side-step 1.2 m, 3 times) still protects against the frame. Test:
  `test_unreachable_surfacing_point_is_given_up_and_the_vehicle_ascends_in_place`.

* Claw stage locked inside the drum (found in mission run int24, seed 1, low-cost suite, after the
  gate and the pinger drum had been handled correctly): the stage was commanded to 0.317 m, ran on at
  full speed into its 0.40 m end stop and stayed there; RECOVER_CLAW timed out and the vehicle spent the
  rest of the run over the drum (every lateral motion blocked by the lowered claw; 15 points). Reproduced
  in isolation (the mission's world and robot without ROS, and a one-joint model): two Gazebo/DART
  behaviours of the SIMULATED joint - a joint driven at exactly its velocity limit (0.15 m/s = the
  controller's `cmd_max`) ignores the stop command and coasts into the end stop, and a joint that hits
  an end stop at speed stays locked there (any command). int21's 3 cm overshoot during the drop was the
  same effect. Simulation fix (`urdf/auv_autonomy.urdf.xacro`): joint speed limit 0.25 m/s (the
  controller still limits the stage to 0.15 m/s) and end stops at -0.02 / 0.42 m, outside the commanded
  0 - 0.40 m; in the same isolated run the stage now stops at 0.317 / 0.400 / 0.000 m and retracts from
  0.40 m. Test: `test_simulated_claw_stage_never_runs_into_its_end_stops`.
* Mission FSM, claw recoveries (same run; they matter for a real actuator too): an obstructed drop used
  to end the acquisition at the first stall although three retries were configured - it now stows the
  claw without lateral motion, re-aligns (ALIGN_DROP) and tries again, up to 3 times. A stage that does
  not retract for 3 s is treated as jammed: the vehicle rises straight up until the claw's lowest point is
  above the drum rim (not above 0.25 m depth), backs off the drum along its approach direction (the drum
  passed to the planner as `tool_in_drum` once the claw is above the rim) and continues with the flares;
  if the rim cannot be cleared it holds rather than dragging the claw sideways. RECOVER_CLAW timeout
  20 → 45 s. Tests: `test_obstructed_drop_is_stowed_realigned_and_retried_a_bounded_number_of_times`,
  `test_jammed_claw_rises_clear_of_the_drum_and_backs_off_before_the_next_task`,
  `test_jammed_claw_lifted_over_the_rim_can_back_off_only_with_the_drum_permission`.

# Changes v3.0 → v3.1

Rulebook: 2027.3.2 (30 Oct 2026) replaces 2027.2.1; no task changed. Figure 5 (arena
diagram) was read for the first time: Surfacing Square moved next to the
orange-flare band near a side wall; mat lateral offset ±1.5 m.

## Simulator realism (simulation only)
* `underwater_optics.py` + `water_effects_node.py`: camera-in-water model per camera
  (attenuation/veil from a ray-cast range image, down-welling, caustics, shadows,
  Snell window, forward scatter, particles, bubbles, auto-exposure, motion blur,
  white balance, noise). Profiles `pool` (default), `turbid`, `dim`, `clear`.
* `ahrs_model.py` + `imu_error_model.py`: consumer-AHRS heading drift and tilt bias.
* `environment.py`: per-seed water/IMU parameters and ±3° hand-placement start heading
  (independent random streams: the props of a seed are unchanged).
* Respawn of perception, mapping, acoustics, manipulator, controller and simulated sensors.
* `run_missions.py` scenarios: turbid_water, dim_light (water model), clear_water,
  poor_imu, low_cost_suite, qualification_low_cost.

## Vehicle software (auv_autonomy, object_detection)
* Grey-world colour constancy before colour decisions (detector, gate keypoints).
* Flare size gate (implied height above the floor contact) relabels orange / task flares.
* Floor-line heading correction in the VO (pool-aligned odometry frame); evaluator
  and analysis compare in the pool axes.
* Low-cost suite: `floor_plane_prior` (depth + surveyed pool profile), planner runs
  without an obstacle sonar (`require_obstacle_sonar: false`).
* Mission FSM: gate search heading sweep; gate normal limited to the pool axis ±15°;
  crossing on a well-mapped gate when the detector loses it at the standoff; task
  flares only beyond the gate plane; no flare contact without seeing its golf ball.
* Planner: golf-ball obstacles only 0.6–1.0 m above the floor and below 0.35 m depth.
* Flare result evidence (found in mission run int20, seed 1: the FSM claimed the yellow
  flare while the referee counted none). The flare had been placed from ONE golf-ball
  sighting whose size-based range was 30 % short, the stroke ended ~1 m before the real
  rod, and the ball — still visible straight ahead at a range that no longer matched the
  estimate — was declared gone. Now: a flare located from golf balls takes the position
  of the mapped (often uncoloured) rod those sightings sit on, else their median; the
  planner exempts that rod track by id during the stroke; a ball seen on the flare
  bearing at the top's height at ANY range resets the "unseen" timer and, after the
  stroke, re-locates the flare and triggers a bounded re-bump; "dislodged" is claimed
  only if the hull reached the rod (front within 0.15 m of its axis, or stopped by it),
  otherwise "unverified". Tests: `test_ball_still_on_the_flare_bearing_is_never_claimed_dislodged`
  (int20 replay), `test_ball_lost_during_the_stroke_needs_the_hull_at_the_rod`,
  `test_flare_located_from_golf_balls_uses_the_mapped_rod_not_one_sighting`,
  `test_uncoloured_rod_is_exempt_only_with_its_own_track_id`; each fails on the previous logic.
* Launch with the Gazebo GUI / RViz on a machine with the pip `opencv-python` wheel (reported by the
  user, v3.1 interim): the launch process imported OpenCV (environment draw → underwater_optics), whose
  wheel sets `QT_QPA_PLATFORM_PLUGIN_PATH` to its bundled Qt; Gazebo's GUI and RViz inherited it and
  aborted ("Could not load the Qt platform plugin xcb"), which stopped the whole launch. The water
  profiles moved to the OpenCV-free `water_profiles.py`, and the simulation launch files remove
  OpenCV's Qt variables before starting processes.
* Golf-ball rod colour with colour constancy (task_perception, `white_balance: gray_world` as in the
  detector and localizer): on the water-model frames of the red flare, 12 golf-ball sightings read
  red 1×, blue 4×, unknown 7× in the raw frame and red 9×, unknown 3×, never blue with grey world
  (`validation/water_model/golf_ball_rod_colour.txt`; the int21 misread). Test:
  `test_rod_colour_uses_the_colour_constant_frame`.
* `robot.launch.py`: the floor-prior node received `robot.yaml` as a ROS params file, which also holds
  launch settings (cameras) and was rejected by the parameter parser - the node crash-looped (found by
  the v3.1 launch smoke test); its block is now passed as a dict.
* `stm32_bridge` loopback: the firmware model ran on wall time while the bridge timer runs on ROS
  time; with Gazebo at 0.25× real time the model saw 150 ms gaps and latched FAILSAFE in
  `mode:=thrusters`. The model now runs on the node's clock.
* Blind gate crossing after 4 structural PnP measurements instead of 6 (mission run int22: the gate was
  validated from 5 measurements, not re-detected at the 1.6 m standoff, and ALIGN_GATE timed out).
* Obstacle persistence - tried and DISABLED. Mission run int21 (low-cost suite) touched a gate post on
  the way back to the Surfacing Square: the planner drops tracks older than 30 s and the odometry had
  drifted 0.9 m since the gate was mapped. Keeping the gate (and the orange flare) as obstacles with
  an age-proportional inflation was tried in three variants: kept before the gate was passed, the
  inflated posts closed the opening (first three batch attempts: 5 points each); the orange flare
  kept, a spurious orange track on a gate post stopped CROSS_GATE (int22); kept only after the gate,
  the passed gate grew around the vehicle still 1 m beyond it and no route could start (int23, 150 s
  in place). The released default keeps none (`PERSISTENT_AFTER_GATE = ()`, v3.0 behaviour); the
  mechanism (`persistent_labels`) and its test remain. The return-trip gate touch is a known
  limitation (docs/LIMITATIONS.md).
* Flare colour veto (found in mission run int21): one golf-ball sighting whose rod read
  'blue' on the correct red flare stayed in the planner's view for three ticks and vetoed it;
  the red flare was excluded and never knocked although the vehicle later passed 0.8 m from
  it. The veto now counts distinct sightings per rod colour at the flare top (ray + range +
  height association) and needs ≥ 3 of another colour and more than twice the target colour's.
  Test: `test_rod_colour_veto_needs_distinct_sightings_and_a_majority`.
* Grasp (found in mission run int21, low-cost suite: three "fingers blocked" verdicts, reacquisition
  lost): the claw extension was fixed when lowering began, the vehicle then sank 2 cm and the
  floor prior (pool floor, 1 cm below the drum's inner floor) was taken as an inner-floor
  measurement, so the closing finger tips met the drum floor; the verdict came after a fixed
  1.6 s, 0.05 s before the fingers reported closed. Now the extension keeps the palm height
  while lowering, the cage is judged when the claw stops moving (≤ 4 s), a blocked closure
  raises the palm 5 mm, and a floor prior is never used as the drum's inner floor
  (`arena_altitude_measures_drum_floor`). Tests: `test_grasp_palm_height_follows_the_depth_and_waits_for_the_fingers`,
  `test_floor_prior_is_not_taken_as_the_drum_inner_floor`.
* `scripted_motion` (module tests), `mission` launch argument.

## New packages and folders
* `auv_hardware`: thruster allocation (6 thrusters, rank check, grouped saturation),
  velocity control, thrust curve, slew; STM32 bridge (protocol, arming service,
  link supervision, e-stop, pressure depth, claw presence, battery); claw servo
  driver; hydrophone board driver (+ order-link text lines); firmware reference model.
* `auv_bringup`: `simulation.launch.py` (modes full/qualification/navigation/
  perception/localization/thrusters, suites) and `robot.launch.py`.
* `firmware/`: STM32 hub and hydrophone logic, ESP32 order transmitter, host tests.

## Tools and docs
* `scripts/batch_report.py` (competition metrics with Wilson intervals),
  `scripts/check_thruster_chain.py`; `check_autonomy.py` covers the new
  simulation-only modules, auv_hardware and robot.launch.py.
* New docs: REQUIREMENTS, SIMULATOR, HARDWARE, ACOUSTICS_HARDWARE, THRUSTERS,
  SIM_TO_REAL, DEPLOYMENT, THRESHOLDS, TESTING, COMPETITION_CHECKLIST,
  PROJECT_STRUCTURE; diagrams in docs/img.

# Changes v2.4 → v3.0

Defects and their fixes are listed in docs/AUDIT.md; this is the per-package summary.

## Unchanged
`src/simple_auv_simulation` (except the advanced robot `urdf/auv_autonomy.urdf.xacro`),
`src/auv_manager_pkg`, `src/open_vins`, the detector weights and model. The original
launch files, pool, textures and lighting are byte-identical to v2.4.

## `src/object_detection_auv`
* `colour.py`: optional thin-structure colour evidence for flares (`thin_flare_evidence`,
  enabled only by the advanced detector node; see docs/PERCEPTION.md); everything else
  (3 shape classes, weights, original interfaces, original-mode behaviour) unchanged.

## New packages
* `src/auv_gz_plugins` — Gazebo systems: `HydrodynamicBody`, `CagingGripper`,
  `WorldMonitor`, `JointStateRate` (README inside).

## `src/auv_nav_msgs`
* New: `BallObservation`, `BallObservationArray`, `ManipulatorState`.

## Advanced robot (`urdf/auv_autonomy.urdf.xacro`)
* Caging claw: prismatic stage (0.40 m) + 4 fingers + palm presence switch,
  joint position controllers, gripper system, 50 Hz joint states.
* Up camera (Surfacing Square); hydrophone array moved out of the down camera's view.
* xacro arguments for camera resolution / rates, IMU rate, gripper fault injection.

## `src/auv_autonomy`
* Mission: `mission_fsm.py` (new, explicit feedback-driven FSM; replaces
  `mission.py`); profiles `full_tasks`, `navigation_demo`, `qualification`;
  e-stop / abort / stop / reset services; time management; zone-exit point chosen
  clear of mapped props and walls; flare stroke length covers the flare-position
  uncertainty (incl. drift since the rod was last ranged) and stops on a stall
  against the rod; "golf ball gone" is concluded only from frames in which the
  ball would be visible, and only if it had been seen on that flare top before
  (golf balls matched to the flare top by their camera ray); contact permission
  kept while backing off the bumped flare; Surfacing Square: median of recent
  template fits, an up-camera marker fix below a mid-side marker before the
  centre, surfacing point clear of the frame with side-steps if the ascent is
  blocked.
* Planning: a pool wall seen by the obstacle sonar replaces its 2σ-inflated
  start-frame prior; an exception in the mission FSM is caught by the planner
  (published `fsm_exception`, hold, fail-safe surfacing after 3 s) instead of
  killing the node; array-holding data classes compare by identity (a
  `Target in list` test had crashed the planner in a mission run).
* Planning: holonomic candidates, rectangle footprint with claw/ball vertical
  extent, braking rollouts with latency, semantic permissions (flare contact,
  drum overflight, tool in drum), escape from inflated footprints, relative
  servo mode, golf-ball obstacles, hold reasons with the limiting obstacle.
* Mapping: drum echoes below the vehicle explained, blocked goals routed to the
  nearest free cell, route-out of the inflated map.
* Tracking: tentative/confirmed track management, drift-aware association,
  600 s persistence of confirmed static tracks; observations with σxy > 1.5 m
  (range cues in conflict) neither start nor confirm tracks; covariance
  intersection with a trace-based weight (an imprecise observation no longer
  inflates a precise track).
* Localization: see docs/LOCALIZATION.md (self-occlusion mask, prediction-seeded
  KLT, aliasing/zero-motion gates, distance-based covariance, clock-lead tolerant
  freshness, IMU-sync wait on the node clock).
* Perception: Surfacing-Square markers checked for saturation, apparent size and
  spacing; single-marker correction of the square centre; floor-contact + known-width ranging with a near-side σ
  consistent with its input noise (checked by Monte Carlo); overhead drum
  circle fit with plausibility gates; new `task_perception` node (payload ball,
  golf balls, mat coverage, Surfacing Square, overhead drums).
* Acoustics: drum association with an explicit unmapped hypothesis and target-zone
  prior.
* Manipulation: `manipulator_supervisor` (goals → actuator commands, measured state).
* Communication: `comms.py` frame protocol, `comms_receiver`, operator tool
  `send_flare_order`; simulation-only `sim_topside_modem`.
* Control: single controller with Euclidean acceleration limit, lowest-point
  descent limit, blocked-descent detection, latched e-stop.
* Simulation only: randomized rule-sized layouts (`scenario.py`), physical props
  (hanging qualification gate, drums with interiors, golf balls on rods, floating
  Surfacing Square, mat), sonar with beam width, hydrophone PCM with multipath and
  interference, sensor fault injector, referee (`evaluation_node.py`), optional
  Python Gazebo bridge.
* Launch: `simulation.launch.py` / `hardware.launch.py` rewritten (one coordinator,
  one controller; no simulation process on hardware).

## Scripts
New: `run_missions.py`, `mission_recorder.py`, `analyze_runs.py`,
`benchmark_components.py`, `vo_bench.py`, `record_vo_sequence.py`,
`run_full_tasks.sh`, `run_qualification.sh`, `run_navigation_demo.sh`.
Updated: `setup_autonomy.sh`, `build_autonomy.sh`, `check_autonomy.py`,
`check_ros_runtime.py`, `record_autonomy.sh`, `diagnose_autonomy.py`.
Retired (v2.4 synthetic benchmarks for removed code): `benchmark_autonomy.py`,
`benchmark_localization_recovery.py`, `plot_autonomy_validation.py`.

## Tests
`tests_autonomy/`: FSM, perception, ROS-contract (all nodes with message
stand-ins), navigation core, scenario rules; v2.4 tests of removed modules removed.

## Documentation
New `docs/` set (README table); v2.4 notes kept in `docs/history_v2.4/`.
