# Tests: per task, full missions, how to run

Three levels: unit/contract tests (seconds, no simulator), native Gazebo missions
with the referee (simulation truth used only by the referee and the analysis), and
hardware-chain checks without hardware (loopback). Results: docs/VALIDATION.md.

## How to run

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
python3 -m unittest discover -s tests_autonomy -v          # autonomy, simulator realism, hardware layer
python3 -m unittest discover -s detector_update_tests -v   # detector / colour (needs the detector deps)
make -C firmware test                                      # STM32 firmware logic on the host (gcc)
python3 scripts/check_autonomy.py                          # structure: truth isolation, unique publishers
# thruster chain (ROS -> serial -> firmware model), no hardware:
ros2 launch auv_bringup robot.launch.py mode:=thrusters hub_port:=loopback hydrophones:=false &
python3 scripts/check_thruster_chain.py
# randomized full missions (recommended low-cost suite) + stress scenarios (headless):
python3 scripts/run_missions.py --scenarios low_cost_suite --seeds 20 --start-seed 1000 --camera-profile ci --bridge python --out ~/sauvc_eval
python3 scripts/run_missions.py --seeds 1 --start-seed 2000 --camera-profile ci --bridge python --out ~/sauvc_stress \
    --scenarios turbid_water,dim_light,poor_imu,camera_outage,acoustic_interference,gripper_fault,front_dropout,unknown_obstacle \
    --launch-arg obstacle_sonar:=false --launch-arg bottom_ranging:=prior
python3 scripts/run_missions.py --seeds 1 --start-seed 2000 --camera-profile ci --bridge python --out ~/sauvc_qual \
    --scenarios qualification_low_cost,qualification,navigation_demo
python3 scripts/run_missions.py --scenarios nominal --seeds 5 --start-seed 1000 --camera-profile ci --bridge python --out ~/sauvc_reference
python3 scripts/analyze_runs.py ~/sauvc_eval/*             # mapping / localization vs truth -> analysis.json
python3 scripts/batch_report.py ~/sauvc_eval ~/sauvc_stress ~/sauvc_qual ~/sauvc_reference --md report.md
```

## Task → tests

| Task (prompt §13) | Unit / contract tests (tests_autonomy unless noted) | Simulation evidence (run_missions scenarios, referee) |
|---|---|---|
| Gate detection | detector_update_tests (3 shapes, gate colours); `test_gate_sonar` (post pairs); landmark tests (gate anchors); `test_gate_normal_far_from_the_pool_axis_is_replaced_by_the_axis` | every full / navigation / stress run: `navigation` rate; frames in validation |
| Gate crossing | `test_gate_pass_requires_rear_of_hull_beyond_plane`, `test_aligned_without_fresh_fix_crosses_a_well_mapped_gate_after_a_wait`, `test_gate_range_uncertainty_does_not_close_the_clear_width`, referee whole-hull test | referee `navigation` + gate touches |
| Flare detection | colour tests (all flare colours, thin rods, lane lines, water), `detector_update_tests/test_water_colour.py` (shipped colour models on 53 held-out labelled views, sub-pixel rods, edge boxes, gate post up close), `test_gray_world_restores_red_under_cyan_cast`, `test_implied_height_separates_orange_from_task_flares_at_any_colour`, golf-ball ray matching | `detection_by_class` (flares mapped), flares knocked; colour after YOLO box by box on labelled views: `scripts/colour_dataset/` (docs/VALIDATION.md §4.4) |
| Flare avoidance | `test_orange_can_never_be_contact_exempt`, `test_flare_track_short_of_the_gate_is_never_a_task_flare_target`, `test_no_contact_without_seeing_the_golf_ball_at_the_standoff`, avoidance threshold tests | orange-flare aborts (must be 0), min clearance per prop |
| Flare knock (result evidence) | `test_flare_success_requires_the_golf_ball_to_disappear_from_the_top`, `test_ball_still_on_the_flare_bearing_is_never_claimed_dislodged` (replay of mission run int20), `test_ball_lost_during_the_stroke_needs_the_hull_at_the_rod`, `test_flare_located_from_golf_balls_uses_the_mapped_rod_not_one_sighting`, `test_uncoloured_rod_is_exempt_only_with_its_own_track_id` | flares knocked (referee) vs flares claimed (FSM): false claims must be 0 |
| Drum detection | overhead rim fit, floor-contact ranging, implausible drum tracks, `test_down_camera_can_see_complete_drum_rim_at_alignment_offset` | drums mapped; acquisition |
| Drum approach / drop | `test_align_drop_is_a_staged_relative_visual_servo`, `test_deploy_requires_release_feedback_and_bounded_recycling`, `test_deposit_is_claimed_only_when_the_ball_is_seen_inside_the_drum` | `acquisition_any_drum`, false claims |
| Pinger homing | `test_45khz_tdoa_bearings`, noise/wrong frequency/interferer, association tests (`test_the_pinger_drum_wins_once_mapped`, `test_a_lone_wrong_drum_cannot_win…`); firmware Goertzel + capture + deskew | `acquisition_pinger_drum`; acoustic interference / dropout stress |
| Object manipulation | grasp / retention / claw geometry tests, manipulator contract test, referee reacquisition test; claw servo driver + hub presence flag | `reacquisition`, gripper_fault stress |
| Localization recovery | keyframe recovery suite, landmark localization suite, VO coasting bounds, `test_filter_converges_and_gates_outliers` (heading), camera fault injector test | camera outage / dropout / low texture / poor IMU stress; localization RMSE, NEES |
| Lost-object recovery | `test_retention_monitor_starts_recovery_when_the_ball_is_lost`, flare candidate re-identification, track expiry tests | recovery success metric (batch_report), gripper fault |
| Full mission | FSM suite (every timed state has a failure transition, time management, e-stop/abort, qualification, demo never claims) | 20 randomized seeds + stress scenarios: task success %, completion %, collisions, detection, localization, time, recovery, failure causes |
| Thruster integration | allocation, saturation, curve, slew, protocol, hub model (arming, failsafe, e-stop, leak) + `make -C firmware test` | `scripts/check_thruster_chain.py` (loopback) |
| Simulator realism | `test_sim_realism.py` (water optics ranges, red loss with range, motion blur, Snell window, AHRS drift, floor lines, floor prior) | `clear_water` vs nominal comparison |

## What the numbers mean

The referee scores physical outcomes in Gazebo (e.g. a flare counts only if its
golf ball fell, the drop only if the ball rests in a drum). Rates are reported
with Wilson 95 % intervals because 20 runs give wide intervals. A simulated
success rate is not a prediction of pool performance (docs/LIMITATIONS.md).
