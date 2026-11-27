# Validation record (v4.0; v3.1.2 record below)

## v4.0.6 — gate crossing after detection (28 Nov 2026)

Two front-camera frames from the team's Gazebo run (400 x 300, recovered from screenshots, the
detector's drawn box used as the gate box): at 160 s (gate 3.4 m ahead) keypoints fail on the
grey-world frame ("insufficient visible height") and succeed on the raw frame, 4-point fit
3.39 m ahead, 0.10 m right; at 205 s the posts measure 95-100 px for a 122 px separation (full
posts ~119 px: feet below the image), 4-point fit 5.4 px off (limit 4), post-tops fit 3.11 m
ahead, 0.46 m left - and 1.38 m between camera and opening centre: the vehicle was at the
surface (most likely after giving up on the gate). Tests: 248, OK (new: tops fit on projected
gates and its horizon refusal, contrast keypoints where the HSV red band misses the post, boxes
confirming a fitted gate, search parking at an unconfirmed gate, crossing wait without
left/right, 3 m hold until the opening depth). Headless, all tasks in rule order: seeds 1-8
8/8 (gate mean 35.5 s); seeds 9-16 with the front detector at 3 Hz, 80 % of boxes without a fit
and 2-8 s detector blackouts 8/8 (gate mean 44.0 s, max 71.1 s), no re-search, no contact.
Not run: Gazebo.

## v4.0.5 — gate detection in the competition pool (28 Nov 2026)

The front-camera frame of the team's Gazebo run (v4.0.4, 53.5 s, "0 objects"; 400 × 300 camera
profile `ci`, recovered from the screenshot) was run through the detector's ONNX export (OpenCV
DNN, ultralytics letterbox): best gate score 0.009. The same export on the rulebook's 2022 gate
photo: 0.909 (the decoding is right). Variants of the frame: grey world 0.21, light median 0.15,
denoise + grey world 0.37, gate region at 2x + denoise + grey world 0.67 - the colour cast and
grain of the big pool's frames, not the gate model, defeat the learned detector.
`colour_gate_proposals` on the same frame (320 × 240, 400 × 300, 640 × 480, 800 × 600): one box
around the gate each time; `gate_keypoints` + `gate_pose`: 3.39-3.42 m ahead, 1.80-1.81 m left,
normal toward the camera, sigma 0.12 m. 2-15 ms per frame on this machine.
`python3 -m unittest discover -s tests_autonomy`: 242 tests, OK; `detector_update_tests`: 20 of
21 run, OK (as before, one needs the real PyTorch). Not run: Gazebo (the next team run is the
check).

## v4.0.4 — gate strategy and faster tasks (27 Nov 2026)

Same environment (no ROS 2 / Gazebo). `python3 -m unittest discover -s tests_autonomy`: 239
tests, OK (new: search line beyond the orange zone and sweep order, gate memory across tracker
ids and against a single far detection, camera lock and crossing from the window, local
reacquisition and search around a lost gate, band pass for the flares, square cruise and
tolerance). `scripts/check_autonomy.py`: passed.

The headless gate camera now follows the pipeline (both posts and the whole gate in the image,
viewing angle < 65 deg, pose range, detection probability falling with range, +-6 % range bias,
tracker re-initialisation after gaps, detector boxes without a pose up to 3 m beyond); the
v4.0.3 numbers below were made with the old, easier model (gate seen from the start box).

| Batch (v4.0.4) | Runs | All tasks, rule order | Gate passed: mean / max | Gate re-searches / touches | Mission time mean / max |
|---|---|---|---|---|---|
| seeds 1–16, pose range 7 m | 16 | 16 | 35.0 / 38.1 s | 0 / 0 | 386 / 435 s |
| seeds 9–16, pose range 4 m (murky) | 8 | 8 | 36.0 / 42.7 s | 0 / 0 | 387 / 440 s |
| seeds 1–12, 6 m, flaky detector (2–8 s blackouts, 2x bias) | 12 | 12 | 40.1 / 52.2 s | 0 / 0 | 388 / 441 s |
| seeds 17–24, flares_first | 8 | 8 | 34.3 / 38.5 s | 0 / 0 | 409 / 477 s |
| seeds 25–36, manual lamp 20 s after listening starts | 12 | 12 | 33.5 / 37.8 s | 0 / 0 | 426 / 490 s |
| seeds 43–46, lamp never on (no order bonus) | 4 | 4 (flares nearest-first) | 35.2 / 37.6 s | 0 / 0 | 495 / 526 s |

Same flaky-detector batch with the v4.0.3 mission logic: 11/12 (seed 1 touched the orange flare
while sweeping inside its zone: abort), gate mean / max 46.3 / 65.9 s, mission mean 459 s.
Time per phase, seeds 1–16 at 7 m (v4.0.3 -> v4.0.4): Surfacing Square 126 -> 77 s (alignment
78 -> 29 s), flare search 93 -> 50 s, mat exit 22 -> 10 s; the gate phase 31 s.

## v4.0.3 — task order, manual lamp, straight transits, venue (27 Nov 2026)

Same environment as v4.0 below (no ROS 2 / Gazebo). `python3 -m unittest discover -s
tests_autonomy`: 233 tests, OK (new: planner faces the travel direction and turns before
driving; payload-ball colour inside the down camera's HSV range; 8 lane lines and the flare
band behind the gate line; reacquisition after an unseen release, 30 s give-up; manual
listening time; gate-line flare filter). `scripts/check_autonomy.py`: passed.

Headless missions after all v4.0.3 changes (`task_sequence` = drop -> leave the mat -> pick
up -> [listen -> lamp ->] flares, in the task order's sequence):

| Batch | Runs | Gate | Pinger drop | Zone exit | Reacquired | 3 flares | In order | Square | Orange contact | Task sequence | Time mean / max |
|---|---|---|---|---|---|---|---|---|---|---|---|
| seeds 1–16, simulated team | 16 | 16 | 16 | 16 | 16 | 16 | 16 | 16 | 0 | 16 | 491 / 553 s |
| seeds 17–24, flares_first | 8 | 8 | 8 | 8 | 8 | 8 | 8 | 8 | 0 | 8 | 540 / 608 s |
| seeds 25–36, manual lamp 20 s after listening starts | 12 | 12 | 12 | 12 | 12 | 12 | 12 | 12 | 0 | 12 | 537 / 678 s |
| seeds 37–42, manual lamp 100 s after listening starts | 6 | 6 | 6 | 6 | 6 | 6 | 6 | 6 | 0 | 6 | 604 / 676 s |
| seeds 43–46, lamp never switched on | 4 | 4 | 4 | 4 | 4 | 4 | 0 (no order) | 4 | 0 | 4 | 571 / 611 s |

Found and fixed on the way: with the flare band read at the drawing's pixel scale
(12.5–18.3 m) a flare could stand 0.3 m behind the gate line, where the vehicle's gate-plane
filter ignored it (seed 40: 2 of 3 flares). The band now keeps the drawn gap behind the gate
line, and a rod level with the gate line but > 2.25 m to its side is accepted. The headless
referee's mat-exit check used the vehicle's mat prior instead of the true mat (now fixed).
Runs are ~100 s longer than v4.0 (turn-first transits, the pickup after every release, the
wider flare band); the Gazebo runs remain the reference.

## v4.0 — XYZ Octagon, SAUVC 2027 pool (27 Nov 2026)

Environment: Linux container, Python 3.13, NumPy / SciPy / OpenCV, gcc. **No ROS 2, no
Gazebo**: the v4.0 Gazebo build and launch, the C++ `CagingGripper.cc` change and the
ROS-level launch files were not executed. PyTorch could not be installed, so local stub
modules (not shipped) stood in for `torch` / `ultralytics` where the tests import them.

| Check | Result |
|---|---|
| `python3 -m unittest discover -s tests_autonomy` | 226 tests, OK (incl. 18 new in `test_octagon_systems.py`, lamp → camera → decoder contract tests) |
| `detector_update_tests` | 20 of 21 run, OK; `test_shapes_and_colour` needs the real PyTorch (`torch.nn`) |
| `scripts/check_autonomy.py` | passed: xacro-expanded camera / hydrophone / winch transforms equal `vehicle.py`, `cameras.yaml`, `acoustics.yaml`; lamp firmware frame table equals `optical_comms`; truth isolation; launch structure |
| `make -C firmware test` (2-channel and 4-channel hydrophone builds) | 435 + 435 checks, 0 failures (8-ESC hub, winch, protocol) |
| Lamp decoding in the simulated optics (`render_lamp`, 800 × 600, 15 fps) | decoded at 9, 16 and 20 m (first frame pair after ~8.5 s); not at 24 m |
| Two-hydrophone TDOA on synthetic pings | median 8.8 µs, 90th percentile 22 µs; pinger drum chosen after ≥ 6 pings in every tested survey |

Headless missions (`scripts/headless_mission.py`: real MissionFSM, acoustics, lamp decoder
and A* routing; synthetic perception and kinematics; simplified referee):

| Batch | Runs | Gate | Pinger drum drop | Zone exit | Reacquired | 3 flares | Flares in order | Square | Orange contact | Time mean / max |
|---|---|---|---|---|---|---|---|---|---|---|
| seeds 1–30, drums_first | 30 | 30 | 30 | 30 | 30 | 30 | 30 | 30 | 0 | 386 / 505 s |
| seeds 31–45, flares_first | 15 | 15 | 15 | 15 | 15 | 15 | 15 | 15 | 0 | 407 / 486 s |
| seeds 46–53, lamp never switched on | 8 | 8 | 8 | 8 | 8 | 8 | 1 (chance) | 8 | 0 | 474 / 512 s |

In the default order the lamp was decoded at a median of 54 s into the run (while the
vehicle worked at the drums, back camera toward the lamp), so `LISTEN_ORDER` was not
needed; with `flares_first` the vehicle listened before the flares in every run.
Development history of these runs: the first headless attempt failed every drop (the rim
leaves the down camera's view at the rigid-stage drop height) — fixed by working from the
rim-viewing height with the rope; two pickups then failed because the return height also
lost the rim — fixed the same way.


Everything below was executed in the development environment of §1. A result is
reported only if it was actually run; §5 lists what was NOT run. Simulation truth
was used only by the simulated sensors (camera water model, IMU errors, sonar,
hydrophones), the referee and the offline analysis — never by the vehicle software
(`scripts/check_autonomy.py`, contract tests).

**Scope of the numbers.** Every mission number is a simulated score from this
repository's referee in Gazebo: the user's 24.7 × 15.7 m pool model, the
simulated pool water/camera model and AHRS drift of v3.1, the reduced camera
profile, the Python Gazebo bridge, ≈ 0.26× real time. None of it is a measurement
on the real vehicle, in a real pool, or under competition conditions. The
`ros_gz` bridge could not be built in this environment (its build was blocked by
the session's automatic safety classifier); every run used `bridge:=python`.

## V3 flare and winch update

- The seed-1007 replay used 74 Gazebo camera frames. Gate uprights appeared in
  22 flare boxes before the update and zero afterward. Three blue false
  positives on the surfacing frame were removed. The orange navigation flare
  was confirmed in a near-edge view that previously returned `unknown`.
  Separate Gazebo views confirmed orange, red, yellow and blue flare labels.
- All four V3 Gazebo cameras produced live images and camera calibration.
  The three annotated previews used the front, rear and down feeds.
- Two controlled Gazebo physics runs verified release, full zone exit,
  magnetic reacquisition and retention after lifting and moving away.
  The ball rested at the centre in one run and 2 mm from the inner drum wall
  in the other. A mission-state regression test also checks the folded head
  and clearance before transit.
- These checks cover the individual systems and controlled pickup sequences.
  A full autonomous ROS mission and a physical pool trial remain to be run.

The colour confirmation update was checked on 64 seed-1007 Gazebo frames.
The rear orange flare was confirmed on 23 of its 25 detections, up from 20.
One frame displayed its recent colour and the first waited for confirmation.
There were no incorrect confirmed colours in that replay. In a separate front
camera sequence, both red drums at about 8 m confirmed on the second frame.
The labels on all 53 held-out colour test crops matched the previous version.

## 1. Environment actually used

| Item | Used here | Your target |
|---|---|---|
| OS | Ubuntu 24.04 container (2 CPUs, 8 GB RAM, no GPU) | Ubuntu 22.04 (WSL2) / Jetson (JetPack 6) |
| ROS 2 | Humble from RoboStack (conda), Python 3.12 | Humble from apt, Python 3.10 |
| Gazebo | Harmonic, gz-sim 8.10, headless EGL software rendering (llvmpipe) | Harmonic, GPU |
| Bridge | `bridge:=python` (gz-transport Python bindings); `ros_gz_bridge` not built | `bridge:=ros_gz` |
| Cameras | `camera_profile:=ci` (400 × 300; front 6 Hz, down 15 Hz, back 3 Hz, up 2 Hz; IMU 100 Hz) | 800 × 600 |
| Simulated water / IMU | `water:=pool`, `imu_model:=ahrs`, start heading ±3° (defaults) unless the scenario says otherwise | — |
| Real-time factor | 0.25–0.28 with the full stack and the water model | — |
| C compiler (firmware host tests) | gcc 15.3 (conda-forge) | gcc ≥ 9 / arm-none-eabi for the boards |

Exact versions: `validation/environment.txt`.

## 2. Static checks and tests

| Check | Result | Record |
|---|---|---|
| Autonomy, simulator-realism, hardware-layer and ROS-contract tests (`python3 -m unittest discover -s tests_autonomy`) | 197 tests, all passed | `validation/unit_tests_autonomy.txt` |
| Detector / colour tests (`detector_update_tests`, incl. 53 held-out labelled views with the shipped colour models) | 36 tests, all passed | `validation/unit_tests_detector.txt` |
| Non-ROS modules under Python 3.10 / numpy 1.26.4 / OpenCV 4.10 / SciPy 1.15 (compatibility with Ubuntu 22.04), incl. the colour tests | 188 tests, all passed | `validation/unit_tests_py310.txt` |
| STM32 firmware logic on the host (`make -C firmware test`, gcc `-Wall -Wextra -Werror`) | 25 checks, 0 failures | `validation/firmware_host_tests.txt` |
| Structure: truth isolation, single coordinator/controller, launch files (`scripts/check_autonomy.py`) | passed | `validation/structural_and_runtime_checks.txt` |

Regression tests were added for each defect found in the development missions of §4.1.
Four of them were also run with their fix disabled and failed as expected
(`test_ball_still_on_the_flare_bearing_is_never_claimed_dislodged`,
`test_ball_lost_during_the_stroke_needs_the_hull_at_the_rod`, the reach case of
`test_flare_success_requires_the_golf_ball_to_disappear_from_the_top`,
`test_ball_of_the_flare_colour_beside_the_expected_top_corrects_the_bearing`), and the four
v3.1.1 tests against the v3.1 FSM and robot model
(`test_obstructed_drop_is_stowed_realigned_and_retried_a_bounded_number_of_times`: FLARES
instead of ALIGN_DROP; `test_jammed_claw_rises_clear_of_the_drum_and_backs_off_before_the_next_task`:
no rise; `test_simulated_claw_stage_never_runs_into_its_end_stops`;
`test_unreachable_surfacing_point_is_given_up_and_the_vehicle_ascends_in_place`: no ascent); the others
reproduce the recorded situation but were not run against the old code.

## 3. Launch entry points and hardware chain (no hardware)

Each `auv_bringup` entry point was launched headless (`bridge:=python camera_profile:=ci seed:=1`)
for a fixed wall time; node and topic lists, topic rates (wall clock, Gazebo at ≈ 0.27× real
time) and error lines were recorded (`ros2 node list`, `ros2 topic list`, `ros2 topic hz`).
Records: `validation/launch_smoke/`.

| Entry point | Result |
|---|---|
| `simulation.launch.py mode:=perception suite:=low_cost` (150 s) | 17 nodes, 62 topics; front camera 1.8 Hz, down camera 4.5 Hz, tracked targets 1.4 Hz, golf/payload balls 2.2 Hz, odometry 5.3 Hz, acoustic association 0.6 Hz, mission status 2.6 Hz (wall clock; × 1/0.27 in simulated time) |
| `simulation.launch.py mode:=localization pattern:=lawnmower loops:=1` (420 s) | 17 nodes; scripted motion on the vehicle's own odometry; `/evaluation/localization`: 1738 samples, RMSE 0.14 m, max 0.29 m |
| `simulation.launch.py mode:=thrusters` (180 s) | 21 nodes; thruster allocation → STM32 hub firmware model (loopback) on the mission's commands: `/thrusters/pulses` 13.6 Hz (= 50 Hz simulated), hub state ARMED. First run: hub latched FAILSAFE — the model ran on wall time while the bridge runs on simulated time (fixed; re-run above) |
| `robot.launch.py mode:=dry_run hub_port:=loopback hydrophones:=false` (60 s, no simulator, no hardware) | 13 nodes (vehicle stack, hub bridge, thruster manager, floor prior); `/hardware/status` 50 Hz, `/mission/status` 10 Hz, mission idle, never armed. First run: the floor-prior node crash-looped (`robot.yaml` passed as a ROS params file; fixed; re-run above) |

The only tracebacks left in these logs are the `KeyboardInterrupt`s of the final shutdown.

Thruster chain, ROS → serial protocol → STM32 hub firmware model (loopback), with
`ros2 launch auv_bringup robot.launch.py mode:=thrusters hub_port:=loopback hydrophones:=false`
and `python3 scripts/check_thruster_chain.py`: **14/14 checks passed** (hub status, arming,
surge/sway/yaw/heave → distinct six-thruster pulse patterns applied by the hub with slew
limiting, command timeout → neutral, e-stop → ESTOP and neutral outputs).
Record: `validation/hardware_chain_check.txt`.

## 4. Simulated missions

### 4.1 Development missions (single attempts, seed 1, `full_tasks`, flare order Y-R-B)

Used to find defects before the batch. Each finding was traced in the recorded topics
and fixed with a regression test (docs/CHANGES.md).

| Run | Configuration | Referee result | Finding → change |
|---|---|---|---|
| int17a | reference suite, first water calibration | 5 pts (SEARCH_GATE timed out at 188 s → abort, surfaced) | pool water far too hazy: the detector lost the gate beyond ~5 m; water nodes used 76 ms CPU per frame (BLAS threads) → water model recalibrated (gate detected to ~7 m), single-threaded BLAS, lower range-image resolution |
| int18 | reference suite, stopped at 98 s for analysis | — (partial) | first run with the flare size gate: the orange flare was labelled orange; the gate was validated at 30 s but ALIGN_GATE did not converge |
| int19 | reference suite, stopped at 102 s | — (partial) | ALIGN_GATE timed out at 100 s: the detector stopped reporting the gate at the 1.6 m standoff. After int18–19: gate normal limited to the pool axis ±15° (the PnP normal can be far off at range), crossing on a gate mapped ≥ 6 times after 6 s at the standoff |
| int20 | reference suite | 140.14 pts: gate 15, pinger drum 50, reacquisition 60, surfacing 5, timing 10.14; flares 0; 0 touches | (1) FALSE flare claim: yellow flare placed 0.6 m short from one golf-ball sighting, stroke ended ~1 m before the rod, ball still visible on the bearing declared gone → flare placed on the mapped rod / median of sightings, bearing-based evidence, reach requirement; (2) blue flare skipped although its ball was seen in every frame (rod track 0.24 m off sideways) → bearing fix from a ball of the flare's colour; (3) red flare never seen: the 160 s search covered 4 of 8 viewpoints → 240 s, 10 s dwell; (4) VO error 0.58 → 1.45 m over the mat (moving caustics on a texture-less mat, drum walls) → documented, not fixed (LIMITATIONS) |
| int21 | **low-cost suite** (no scanning sonar; floor from depth + pool survey); FSM with the int20 flare fixes | 92.39 pts: gate 15, pinger drum 50, yellow flare 20 (knocked, referee-confirmed; FSM claim correct), surfacing 5, timing 4.39, gate touch −2; reacquisition 0; 0 wall/floor touches | (1) grasp judged "fingers blocked" 3× → extension follows the depth, verdict waits for the claw, floor prior not taken as the drum floor, palm raise; (2) the correct red flare vetoed by ONE golf-ball sighting read 'blue' (counted on 3 planner ticks) → distinct-sighting majority veto; (3) gate touched on the way back to the square (gate track dropped after 30 s, 0.9 m odometry drift) → gate and orange flare persist as age-inflated obstacles, a stale gate is routed around; (4) the red rod read 'blue' because the golf-ball rod colour was taken from the raw frame → rod colour on the grey-world frame (§4.3); (5) blue flare: no golf ball detected at the standoff from that side (perception limit, documented); localization error 0.17 m (50 s) → 0.80 m (450 s) |
| int22 | low-cost suite; all int21 fixes + gate persistent only once passed (orange flare always) | stopped at ~220 s (no score) | (1) gate validated from 5 PnP measurements, not re-detected at the standoff: no blind crossing (needed 6) → ALIGN_GATE timeout, re-validated at 136 s → threshold 4; (2) blind crossing at 164 s stopped for 45 s by a spurious "orange_flare" track on a gate post that the new rule kept as a persistent obstacle → orange flare persistent only once the gate is passed, like the gate |
| int23 | low-cost suite; gate persistent only once passed, blind crossing from 4 PnP measurements | stopped at 222 s (no score kept) | **gate passed at 71 s** (referee: whole hull between the posts, 0.17 m off centre, no touch); then 150 s in place 1 m beyond the gate: the passed, no longer seen gate kept growing around the vehicle (age inflation) and no global route could start → obstacle persistence disabled (v3.0 behaviour) |
| int24 | low-cost suite; first v3.1 package build (obstacle persistence off, blind crossing from 4 PnP measurements, all fixes above) | 15 pts when stopped at 247 s (gate only): gate validated at 27 s, blind crossing at 55 s on 6 PnP measurements, **gate passed at 65 s** (whole hull between the posts, 0.36 m off centre, no touch), pinger drum selected at 72 s, over it at 103 s, claw aligned at 109 s (1.6 mm tool error) | the claw stage, commanded to 0.317 m, ran on into its 0.40 m end stop and locked there; RECOVER_CLAW timed out and the vehicle stayed over the drum (every lateral motion blocked by the lowered claw). Reproduced without ROS on the same world and robot and on a one-joint model: two Gazebo/DART joint behaviours (joint driven at exactly its speed limit coasts into the end stop; joint that hits an end stop at speed stays locked) → simulated stage: speed limit 0.25 m/s (> controller 0.15 m/s), end stops −0.02/0.42 m; isolated re-test: stops at 0.317/0.400/0.000 m and retracts from 0.40 m. FSM: obstructed drop stowed and retried; jammed claw lifted over the rim and backed off the drum (unit tests) |
| int25 | low-cost suite; the int24 code with the corrected simulated claw stage only (the v3.1.1 FSM changes came after this run) | **108.16 pts**: gate 15 (passed at 75 s, 0.05 m off centre, no touch), pinger drum 50 (stage stopped at its 0.316 m target, released at 129 s, deposit seen inside the drum), red flare 20 (459 s) and blue flare 20 (548 s), both referee-confirmed and claimed correctly by the FSM, timing 3.16; 0 gate / wall / floor touches. Not scored: the yellow flare (never located in the 240 s search although passed at 0.67 m; skipped), reacquisition (zone exit at 145 s, ball picked up again on the first grasp at 191 s and still in the cage at the end - presence switch, 2.7 cm from the cage centre - but one finger was pushed to 0.0616 rad at 443 s, beyond the referee's 0.06 rad closed-cage tolerance; the referee criterion was left strict), surfacing (see right). Localization RMSE 0.94 m, final error 1.49 m | the claw fix works in the mission (drop and grasp at the first attempt). The run ended submerged: ALIGN_SQUARE timed out, then SURFACE planned its ascent just outside the square frame toward the side wall, the wall prior (inflated for 1.5 m drift) blocked the way and SURFACE timed out after 120 s at 0.75 m depth → a surfacing point not reached within 30 s is given up and the vehicle ascends in place (unit test; not yet run in a mission) |

### 4.2 Randomized batch: started, NOT completed

The planned batch (`run_missions.py`: seed-1 regression, 20 seeds of the recommended low-cost
suite, 8 stress scenarios, qualification and navigation demo, reference-suite comparison) was
started on the frozen code of 5 Nov 21:36. Its first three attempts - seed 1 (the int21 layout),
1000 and 1001 - all scored **5 points** (surfacing only): the gate was validated, but in
ALIGN_GATE the planner held the vehicle "inside the inflated footprint of gate_post" until the
state timed out, and SEARCH_GATE then timed out. Cause: the persistent-obstacle change made after int21 also kept the gate BEFORE it was passed;
while the detector had lost the gate at the standoff, its age-inflated posts closed the opening
(v3.0 dropped the stale track, which is what allowed the blind crossing). Two further variants
failed in the loop as well (int22, int23, §4.1), so obstacle persistence is disabled in this
release (v3.0 behaviour); the seed-1 low-cost mission was re-run with the released code (int24, then
int25 after the claw fix). The batch was not resumed, so **no randomized
success rates exist for v3.1**; the commands to run it are in docs/TESTING.md, and the three
regression attempts are kept in `validation/batch_attempt/`.

### 4.3 Water model and colour constancy (offline, seed-1 renders)

Gazebo frames of the seed-1 layout passed through `underwater_optics` with three water seeds
per profile (`validation/water_model/`: frames, `gate_detection_range.txt`,
`flare_colour_constancy.txt`, `golf_ball_rod_colour.txt`). Detector confidence ≥ 0.3.

| Check | clear (Gazebo) | pool (default) | dim | turbid |
|---|---|---|---|---|
| Gate detected at 3 / 7 / 9 / 12 m (of 3 water seeds; clear: 1 render) | 1/1, 1/1, 1/1, 1/1 | 3/3, 3/3, 0/3, 0/3 | 1/3, 3/3, 0/3, 0/3 | 0/3 at every distance |
| Red flare (0.8 m × 1.6 cm) detected at 1.5 / 2.5 / 4.0 m | — | 3/3, 3/3, 3/3 | 3/3, 3/3, 0/3 | 3/3, 0/3, 0/3 |
| Its colour, raw frame → grey world | — | red 4, blue 3, unknown 2 → red 9/9 | red 2, unknown 4 → red 6/6 | blue 1, unknown 2 → red 3/3 |
| Golf-ball rod colour (task perception), raw → grey world | — | 12 sightings over pool + dim: red 1, blue 4, unknown 7 → red 9, unknown 3, blue 0 | | none detected |

Turbid water defeats the supplied detector even at 3 m: the `turbid_water` stress scenario is
expected to fail at the gate; the real fix is a detector trained on underwater footage
(docs/LIMITATIONS.md). (v3.1 colour rows above: 9 frames of one flare; the colour step as shipped
in v3.1.2 is measured on 8776 held-out boxes in §4.4.)

### 4.4 Colour after YOLO: labelled simulator views (v3.1.2)

What the colour step does with the boxes the supplied detector really produces, measured box by
box. Records: `validation/colour_after_yolo/` (reports, the list of every wrong colour); tools to
rebuild the dataset: `scripts/colour_dataset/` (README there).

**Dataset.** Eight layouts of the randomized arena: **101–104 to fit** the model,
**201–204 held out** (204 was rendered only after the method was final and evaluated once).
Per layout 268–340 camera poses facing the task objects from 0.5 to 20 m at several headings,
depths and image positions (the static robot teleported in headless Gazebo; 800 × 600 render).
Each render is passed through the simulated water/camera model (`underwater_optics`) as six
variants: 400 × 300 bare render (`water:=clear`), pool (two water draws), turbid and dim water,
and 800 × 600 pool. The supplied YOLO (`shape3_from_best4`, confidence ≥ 0.3) runs on every
variant and its boxes are coloured. Ground truth (simulation truth, used only to score): the
layout projected into each view; a box belongs to the same-shape object it overlaps (flare:
centre within tolerance, ≥ 50 % vertical overlap and 0.5–2× its height; drum: IoU ≥ 0.3);
ambiguous, occluded and gate-overlapping boxes are not scored; a box on no task object counts as
"background" (right answer: no colour). Views whose picture did not match their pose label (the
generator occasionally saved the previous pose's picture; found from geometry and pixels, never
from colour) were removed: 1–7 per layout.

**Procedure.** Features and decision rule were developed on layouts 101–104 with leave-one-layout-
out cross-validation; then layouts 201–203 were evaluated. Their errors showed gate posts seen up
close boxed as "Flare" and read orange; the black-band rule (< 25 % of a flare's rod rows may be
black paint) was added after that, so **201–203 are not an independent test of that rule**;
layout 204 was rendered afterwards and evaluated once.

| Colour step, held-out layouts | boxes | right | unknown | **wrong** |
|---|---|---|---|---|
| **v3.1.2 `water_contrast`**, 201–204, all views | 8776 | 84.1 % | 15.8 % | **0.08 % (7)** |
| … layout 204 alone (untouched) | 2072 | 84.1 % | 15.8 % | 0.05 % (1) |
| … in water: pool / dim / turbid (400 × 300) | 2642 / 1089 / 473 | 92.2 / 93.0 / 76.3 % | 7.7 / 7.0 / 22.8 % | 0.11 / 0 / 0.85 % |
| … pool water at 800 × 600 | 1606 | 86.7 % | 13.3 % | 0 |
| … in water within 0–2 / 2–4 / 4–6 / > 6 m | 1280 / 1835 / 1159 / 1536 | 97.1 / 93.6 / 94.4 / 74.6 % | 2.9 / 6.2 / 5.3 / 25.4 % | 0 / 0.16 / 0.35 / 0 % |
| … bare render (`water:=clear`, no-water model) | 2966 | 73.5 % | 26.5 % | 0 |
| v3.1 hue votes + grey world (same boxes) | 8776 | 63.3 % | 28.0 % | **8.7 % (764)** |
| … of which yellow flares in water | 936 | 0.3 % | 48.1 % | 51.6 % (→ orange 447, → red 36) |
| … of which the orange flare in water | 944 | 7.7 % | 70.2 % | 22.0 % (→ red 208) |

| Per object, in water (v3.1.2) | boxes | right | unknown | wrong |
|---|---|---|---|---|
| red drum | 3002 | 93.8 % | 6.2 % | 0 |
| red flare | 652 | 89.9 % | 9.8 % | 0.31 % (→ orange 2) |
| orange flare | 944 | 85.5 % | 14.3 % | 0.21 % (→ red 1, → yellow 1) |
| yellow flare | 936 | 81.6 % | 18.1 % | 0.32 % (→ red 2, → orange 1) |
| blue flare | 265 | 84.5 % | 15.5 % | 0 |
| blue drum | 11 | 45.5 % | 54.5 % | 0 |

The seven wrong colours: s201_0060 turbid, orange flare → red, 4.0 m; s201_0175 turbid, yellow →
red, 2.4 m; s202_0191 pool, yellow → orange, 3.3 m; s203_0125 turbid, yellow → red, 3.0 m;
s203_0221 pool (both water draws), red → orange, 5.2 m; s204_0042 turbid, orange → yellow, 4.0 m.
Boxes on no task object: 6 of 228 got a colour (v3.1: 59) — the red gate post 3 m away in
turbid water, the green/black gate post 1 m away (1 of its 5 boxes; the other 4 are rejected by
the black-band rule), four small boxes on pool features.

Cross-validation on the fitting layouts (each layout predicted by a model fitted on the other
three, final rule): 9219 boxes, 85.1 % right, 14.9 % unknown, 0.03 % wrong (3).

**Golf-ball rod colour** (task perception, same model; balls matched to the flare top they sit
on), held-out 201–204 in water — yellow / blue / red rods: v3.1.2 356 / 368 / 402 right,
0 / 8 / 0 wrong (blue → red) of 417 / 415 / 441; v3.1: 2 / 48 / 438 right, 52 / 32 / 0 wrong.
Bright blobs that are not on a flare top were given a rod colour 246 times of 4101 (v3.1: 870).

**Detector recall** (same views; objects ≥ 90 % in view, not occluded, ≥ 10 px tall; share of
visible objects that YOLO boxed at all — the colour step can only colour these):

| object | bare render | pool | turbid | dim | in water ≤ 2 m |
|---|---|---|---|---|---|
| red drum | 97 % | 74 % | 24 % | 66 % | 72 % |
| orange flare | 92 % | 53 % | 31 % | 44 % | 100 % |
| red flare | 94 % | 44 % | 22 % | 23 % | 91 % |
| yellow flare | 89 % | 48 % | 16 % | 33 % | 88 % |
| blue flare | 81 % | 17 % | 0 % | 1 % | 24 % |
| blue drum | 80 % | 1 % | 0 % | 0 % | 0 % |

The supplied detector rarely boxes blue objects in the simulated water (a human sees the blue
drum clearly in the same frames); this is a detector limitation that no colour step can repair.
The mission finds the blue drum from above (task perception) and by its pinger.

**In the running stack** (`mode:=perception`, seed 1, `water:=pool` and `water:=clear`, 60
`/perception/colours` messages each; `validation/colour_after_yolo/live_simulation_smoke.txt`):
the detector loads `colour_model.json` in water and `colour_model_no_water.json` for
`water:=clear` and logs the data each was fitted on; colours and "unknown" reasons are published.
No ground truth in this check, and no mission was run with v3.1.2.

**Scope.** Simulator paint, water and camera only; the models must be refitted and checked on
footage of the real pool (docs/CALIBRATION.md §4) before their colours are trusted there.

## 5. Not executed (no claim is made)

* `ros_gz_bridge` (the default bridge on your machine; its build was blocked in this
  environment), the 800 × 600 camera profile, real-time execution, Ubuntu 22.04 / WSL2 itself.
* OpenVINS (`odometry:=openvins`): not built, not run.
* Any hardware: no microcontroller, ESC, thruster, servo, camera, AHRS, pressure
  sensor, hydrophone, transducer or kill switch was run. The STM32/ESP32 board files
  (`main_blackpill.c`, `main_g474.c`, the `.ino`) were not compiled.
* Any real pool or real images: detector accuracy, colour thresholds, VO, ranging,
  acoustics and manipulation are unvalidated outside simulation.
* Detector precision/recall/mAP on real images: no labelled real dataset exists. On simulator
  views only the recall per object (§4.4) and the colour step were measured.
* The 50 × 25 m competition pool (the user's 24.7 × 15.7 m pool model is used),
  currents, divers, real surface waves and glint.
