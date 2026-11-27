# Interfaces: topics, frames, units, QoS (v3.1)

All quantities are SI (m, s, rad, m/s, rad/s) unless stated. Depth topics are
**positive down**; every position/odometry `z` is **up** (`z = -depth`).

## Frames

| Frame | Definition |
|---|---|
| `odom` | pool-aligned start frame: origin at the vehicle position when the estimator starts (spawn), +x along the pool axis towards the gate (the floor-line heading correction removes the hand-placement heading error and the AHRS drift), +z up, `z = -depth`. All maps, tracks and goals are in `odom`. The arena prior in `config/autonomy.yaml` is expressed in this frame (start wall behind the vehicle, gate line ~11.7 m ahead). |
| `base_link` | hull centre; X forward, Y left, Z up. Published `odom → base_link` by the estimator (VO or OpenVINS adapter). |
| `camera_optical_link` (front), `back_camera_optical_link`, `down_camera_optical_link`, `up_camera_optical_link` | REP-103 optical frames (Z along the optical axis). Rotations/mounts in `config/cameras.yaml` must match the URDF (checked by `scripts/check_autonomy.py`). |
| `hydrophone_0..3` | four hydrophones (positions in `config/acoustics.yaml`). |
| claw | prismatic stage below the hull at base (-0.12, 0, -0.15); tool point (cage centre) = stage − 0.055 m (`auv_autonomy/vehicle.py`). |

## Sensor inputs (drivers on hardware; Gazebo / `simulated_sensors` in simulation)

| Topic | Type | Notes |
|---|---|---|
| `/front_camera/image_raw`, `/back_camera/image_raw`, `/down_camera/image_raw`, `/up_camera/image_raw` | sensor_msgs/Image (rgb8/bgr8) | sensor-data QoS; stamps = exposure time |
| `/<cam>/camera_info` | sensor_msgs/CameraInfo | calibrated K, D (plumb_bob or rational_polynomial) |
| `/imu/data` | sensor_msgs/Imu | orientation required (orientation_covariance[0] ≥ 0); ≥ 100 Hz; best effort, depth 400 |
| `/depth_sensor` | std_msgs/Float64 | pressure depth, positive down [m] |
| `/sensors/bottom_points` | sensor_msgs/PointCloud | ≥ 3 down-looking ranges in `down_camera_optical_link` (for the local floor plane) |
| `/sensors/altitude` | sensor_msgs/Range | altitude above the floor |
| `/sensors/obstacle_scan` | sensor_msgs/LaserScan | 360° horizontal obstacle sonar in `base_link` (simulation: 181 beams, 2° × 20° beam, 0.08–6 m) |
| `/acoustics/pcm` | auv_nav_msgs/HydrophoneFrame | 4 synchronized channels, 192 kHz float PCM, channel-major |
| `/joint_states` | sensor_msgs/JointState | `claw_extend` [m], `claw_finger_0..3` [rad] measured |
| `/claw/presence` | std_msgs/Bool | palm presence switch (ball seated in the cage) |
| `/comms/modem_rx` | std_msgs/String | raw frames from the underwater modem driver |
| `/mission/estop` | std_msgs/Bool | reliable, volatile; `true` latches zero thrust and holds the claw until `false` |

## Perception and estimation outputs

| Topic | Type | Publisher | Content |
|---|---|---|---|
| `/perception/detections/<cam>` | vision_msgs/Detection2DArray | three_camera_detector | three shapes (Flare/Gate/Drum) + colour after YOLO (`water_contrast` model or `hue_ranges`) → task labels |
| `/perception/colours` | String JSON | three_camera_detector | colour evidence per box |
| `/perception/detection_image/{front,back,down}` | Image | detection_viewer | YOLO boxes and confirmed colour on the matching source frame |
| `/perception/heartbeat` | String JSON | three_camera_detector | per-camera frame/processing stamps (`_processed`) used for latency budgets |
| `/perception/relative_targets` | auv_nav_msgs/TargetArray (base_link) | metric_localizer | every ranged object of the latest frame, published even when mapping is not allowed (visual servoing) |
| `/perception/tracked_targets` | TargetArray (odom) | metric_localizer | persistent tracks (tentative < 3 hits expire after 4 s; confirmed kept 60 s) |
| `/perception/landmark_measurements` | TargetArray (base_link) | metric_localizer | unique landmarks for estimator re-anchoring |
| `/perception/gate_sonar_status` | String JSON | metric_localizer | sonar post-pair matching |
| `/perception/ranged_image/<cam>` | Image | metric_localizer | annotated ranges |
| `/perception/balls` | auv_nav_msgs/BallObservationArray (base_link) | task_perception | payload ball (in_claw / in_drum / on_floor) and golf balls (on_flare + rod colour) |
| `/perception/overhead_drums` | TargetArray (base_link) | task_perception | drums seen from above; rim circle fit + 0.60 m diameter → metric rim centre |
| `/perception/mat` | String JSON | task_perception | green-mat fraction under the hull footprint `{coverage, visible_px, image_mat_fraction, stamp, altitude_m}` |
| `/perception/surfacing_square` | String JSON | task_perception | `{valid, markers, marker_xy_base_level, centre_base_level, yaw_base_level, rms_m, inliers, centre_std_m, camera, stamp}` (level, base-yaw-aligned frame) |
| `/localization/odom` | nav_msgs/Odometry | visual_estimator | pose in odom, covariance = absolute XY variance, twist in base_link |
| `/localization/valid` | std_msgs/Bool | visual_estimator | tracking (not coasting, not lost) |
| `/localization/status` | String JSON | visual_estimator | `tracking_state` (tracking / coasting / lost), `reason`, inliers, plane fit, σ components, landmark updates |
| `/localization/revision` | std_msgs/UInt32 | visual_estimator | increments when the map frame is corrected (consumers re-anchor) |
| `/acoustics/bearing` | auv_nav_msgs/PingerBearing | acoustic_estimator | base-frame direction, SNR, frequency |
| `/acoustics/estimate` | auv_nav_msgs/PingerEstimate | acoustic_estimator | triangulated XY (odom) after a baseline |
| `/acoustics/association` | String JSON | acoustic_estimator | `{posterior: {track_id: p}, unmapped, best, ambiguous, bearings, baseline_m, unmapped_model, reason}` |
| `/mission/flare_order` | String (transient local) | comms_receiver | validated order `R-B-Y`; never preloaded |
| `/comms/status` | String JSON | comms_receiver | frame counters, last rejection reason |
| `/manipulator/state` | auv_nav_msgs/ManipulatorState | manipulator_supervisor | measured claw state (see message) |
| `/mapping/occupancy` | nav_msgs/OccupancyGrid | autonomy_planner | sonar log-odds map (odom) |

## Commands

| Topic | Type | Publisher → consumer | Notes |
|---|---|---|---|
| `/cmd_vel` | geometry_msgs/Twist (base_link) | autonomy_planner → autonomy_controller | collision-checked intent: linear.x/y, angular.z |
| `/cmd_depth` | std_msgs/Float64 | autonomy_planner → autonomy_controller | target depth, positive down |
| `/cmd_vel_ramped` | geometry_msgs/Twist | autonomy_controller → Gazebo VelocityControl / vehicle thruster mixer | the ONLY thrust command (surge, sway, heave, yaw rate) |
| `/manipulator/goal` | String JSON | autonomy_planner → manipulator_supervisor | `{"extension": m, "finger": rad, "id": int}` |
| `/claw/extend_cmd`, `/claw/finger_cmd` | std_msgs/Float64 | manipulator_supervisor → claw actuators | stage position [m], finger position [rad] (0 closed, 0.75 open) |
| `/control/status` | String JSON | autonomy_controller | `desired`, `ramped`, `command_age_s`, `depth_rate_m_s`, `depth_error_m`, `hold` (e.g. bottom clearance, descent obstructed), `claw_extension_m`, `estop`, `obstruction_depth_m` |

## Mission services and status

Services (std_srvs/Trigger): `/mission/start`, `/mission/stop` (hold, IDLE),
`/mission/abort` (surface; qualification: hold submerged), `/mission/reset`
(fresh attempt: new FSM + cleared map; then `/mission/start`), `/localization/reset`.

`/mission/status` (= `/planner/status`), String JSON, 10 Hz:
`state, profile, reason, motion, command, camera, speed_m_s, localization_std_m,
localization_ok, tracking_state, goal, tool_xy, position, yaw, depth, altitude,
vehicle_bottom_z, collision_check{desired_clearance_m, safe_candidates, candidates,
limiting_obstacle, limiting_track_id, limiting_obstacle_xy, constraint}, pause_counts,
pause_duration_s, route_replans, global_path, tasks{navigation, acquisition,
reacquisition, flares[], surfacing, order_received}, retries, flare_order_received,
mission_elapsed_s, map_revision, manipulator, planner_compute_ms`.

`/mission/fsm`, String JSON: one record per transition
`{t, from, to, reason, evidence}` and per retry/failure.

`/planner/events`, String JSON:
* `motion_hold` — `{reason, state, report}` every time the vehicle is held; for a
  collision hold `reason = "no collision-free braking trajectory: <constraint>"` and
  `report` names the limiting obstacle (label, track id, body-frame position).
* `flare_avoidance_started` — logged when a flare first lies on the commanded path
  inside the trigger distance:
  * `centre_to_axis_m`: horizontal distance from the HULL CENTRE to the FLARE AXIS;
  * `trigger_distance_m = max(1.5, R_c + R_flare + margin + v·latency + v²/(2a))`
    with `R_c` = 0.361 m (circumscribed hull radius), margin 0.12 m, a = 0.25 m/s²,
    latency = max(0.45 s, primary camera age + 0.25 s), `R_flare` = the track's
    radius inflated by 2σ of its relative position;
  * `front_surface_clearance_m = centre_to_axis − R_flare − hull_length/2`;
  * `speed_m_s`, `latency_s`, `stopping_distance_m`.
  The avoidance itself is not a separate behaviour: every command, at every
  distance, passes the braking-trajectory check against the hull rectangle.
* `flare_order_available`, task events (`navigation task complete …`, survey progress),
  `maps_cleared` (after a verified localization correction).
* `fsm_exception` — `{state, error}`: an exception in the mission logic; the
  planner holds and surfaces if it persists for 3 s (docs/TASKS.md).

## Simulation-only topics (never on the vehicle)

`/ground_truth` (Odometry from Gazebo), `/sim/world_state` (object poses and
contacts from `sauvc::WorldMonitor`), `/sim/gripper_state`, `/sim/referee/events`,
`/sim/comms_log`, `/comms/topside_tx`, `/evaluation/score`, `/evaluation/events`,
`/evaluation/localization`. Only `simulated_sensors`, `sim_topside_modem`,
`sensor_fault_injector` and `evaluate_autonomy` use them (enforced by
`scripts/check_autonomy.py`).

## Gazebo ↔ ROS (config/bridge.yaml)

`/clock ← /sauvc/clock` (100 Hz), IMU, four cameras + camera_info,
`/cmd_vel_ramped → /model/auv/cmd_vel`, `/joint_states ← /model/auv/joint_state`
(50 Hz), `/claw/*_cmd → /model/auv/claw/*_cmd`, `/claw/presence`, and the truth
topics above. Either `ros_gz_bridge` (default, `bridge:=ros_gz`) or the
pure-Python `gz_py_bridge` (`bridge:=python`) reads the same file.

## v3.1 additions

| Topic / service | Type | Publisher → consumer | Content |
|---|---|---|---|
| `/<cam>_camera/image_render` | sensor_msgs/Image | Gazebo bridge → `water_effects` (simulation only) | clear-water render before the camera-in-water model |
| `/imu/data_sim` | sensor_msgs/Imu | Gazebo bridge → `imu_error_model` (simulation only) | exact attitude before the AHRS error model |
| `/sim/water_effects` | String JSON | `water_effects` | per camera: frames, dropped, mean ms, exposure, gain, blur px |
| `/localization/status` | String JSON | `visual_estimator` | + `heading_correction_deg`, `heading_std_deg`, `floor_lines_accepted/rejected` |
| `/thrusters/pulses` | std_msgs/UInt16MultiArray | `thruster_manager` → `stm32_bridge` | 6 pulse widths [µs] in config order |
| `/thrusters/thrust` | std_msgs/Float32MultiArray | `thruster_manager` | thrusts [N] after saturation and slew |
| `/thrusters/status` | String JSON | `thruster_manager` | wrench request, saturation scale, feedback axes, stop reason |
| `/hardware/status` | String JSON | `stm32_bridge` | hub state (DISARMED/ARMED/FAILSAFE/ESTOP), kill switch, leak, low battery, claw presence, battery V/A, applied pulses, link age, errors |
| `/hardware/battery` | sensor_msgs/BatteryState | `stm32_bridge` | voltage, current |
| `/hardware/arm` | std_srvs/SetBool | service of `stm32_bridge` | true = ARM (hub accepts only with neutral pulses, kill switch closed, no leak), false = DISARM |
| `/claw/servo_us` | std_msgs/UInt16MultiArray | `claw_servo_driver` → `stm32_bridge` | [channel, pulse µs] |
| `/acoustics/link` | String JSON | `hydrophone_driver` | captures, text lines, dropped, CRC errors |
| `/scripted_motion/status` | String | `scripted_motion` | waypoint / loop (module tests) |

Serial protocol (vehicle ↔ STM32 boards): `auv_hardware/protocol.py`,
`auv_hardware/hydrophone_link.py`, `firmware/common/sauvc_protocol.h`.
