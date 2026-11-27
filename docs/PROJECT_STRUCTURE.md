# Workspace audit and structure (v3.1)

## Packages

| Package | Role | Status in v3.1 |
|---|---|---|
| `src/auv_autonomy` | the vehicle software (perception glue, localization, mapping, planning, mission FSM, control, acoustics, comms, manipulation supervision) + simulation-only nodes (sensor generators, referee) + launch files | **kept, modified** (water/IMU sensor chain, floor-line heading, flare size gate, flare safety rules, gate search/crossing, low-cost suite options, respawn policy, scripted motion) |
| `src/auv_hardware` | vehicle hardware interface: six-thruster allocation + velocity control, STM32 hub serial bridge (arming, failsafe, e-stop, pressure depth, claw presence), claw servo driver, hydrophone board driver | **added** (no vehicle driver existed; kept separate so the simulation does not depend on serial/hardware code) |
| `src/auv_bringup` | entry points `simulation.launch.py` / `robot.launch.py` with module test modes, robot config | **added** (requested launch commands) |
| `src/auv_nav_msgs` | messages: Target(Array), BallObservation(Array), HydrophoneFrame, PingerBearing/Estimate, ManipulatorState | kept |
| `src/object_detection_auv` | 3-shape detector (YOLO weights converted from the user's best_4.pt) + OpenCV colour | **modified**: optional grey-world colour constancy |
| `src/auv_gz_plugins` | Gazebo systems: hydrodynamic bodies (balls), caging gripper, world monitor (referee facts, rate-limited clock), joint-state rate | kept |
| `src/simple_auv_simulation` | the user's ORIGINAL simulator (pool model, meshes, original vehicle and launch) | kept unchanged (the advanced stack reuses its pool and props) |
| `src/auv_manager_pkg` | the user's ORIGINAL mission manager for the original simulator | kept unchanged (original mode) |
| `src/open_vins` | OpenVINS (optional odometry back-end, `odometry:=openvins`) | kept; not built or run here |
| `firmware/` | STM32 thruster hub, hydrophone capture (+ 38 kHz order-link decoder), ESP32 top-side transmitter, shared protocol, host tests | **added** |

The prompt's suggested split (auv_perception, auv_localization, auv_mapping,
auv_planning, auv_control, auv_acoustics, auv_simulation) maps onto modules of
`auv_autonomy` instead of new packages; splitting would not change any behaviour
and would break the user's build scripts:

| Suggested package | Where it lives |
|---|---|
| auv_perception | `object_detection_auv` (shapes + colour), `auv_autonomy/detector_node.py`, `task_perception*.py`, `localizer_node.py` (ranging) |
| auv_localization | `vo_node.py`, `sonar_vo.py`, `keyframes.py`, `landmark_localization.py`, `floor_heading.py`, `floor_prior_node.py` |
| auv_mapping | `tracking.py` (track merge, covariance intersection), `localizer_node.py` (map publication), `mapping.py` (occupancy) |
| auv_planning | `mission_fsm.py`, `planner_node.py`, `planning.py`, `guidance.py` |
| auv_control | `controller.py` (velocity/depth), `auv_hardware/velocity_control.py`, `thruster_allocation.py` |
| auv_acoustics | `acoustics.py`, `acoustic_node.py`, `auv_hardware/hydrophone_*`, `firmware/hydrophone` |
| auv_simulation | `scenario.py`, `sim_sensors.py`, `underwater_optics.py`, `water_effects_node.py`, `ahrs_model.py`, `imu_error_model.py`, `environment.py`, `evaluation_node.py`, `sim_topside_modem.py`, `sensor_fault_injector.py`, `gz_py_bridge.py`, `auv_gz_plugins` |
| auv_interfaces | `auv_nav_msgs` |

## Important files (auv_autonomy)

| File | Purpose |
|---|---|
| `launch/simulation.launch.py` | generates the layout + environment, writes the world, starts Gazebo, the bridge, sensor generators, the vehicle software and the referee |
| `launch/hardware.launch.py` | vehicle software only (used by auv_bringup robot.launch.py) |
| `config/autonomy.yaml` | every tunable parameter of planner, FSM priors, VO, controller (THRESHOLDS.md) |
| `config/cameras.yaml`, `config/acoustics.yaml`, `config/bridge.yaml` | camera mounts, hydrophone geometry, Gazebo ↔ ROS topics |
| `detector_node.py` | three-camera scheduling of the detector, colour, heartbeat |
| `localizer_node.py` | metric ranging (floor contact, known width/height, gate PnP), flare size gate, tracks, landmark measurements |
| `tracking.py` | tentative/confirmed tracks, trace-weighted covariance intersection, informative-observation gate |
| `vo_node.py` / `sonar_vo.py` / `keyframes.py` | plane-assisted down-camera VO, keyframe recovery, IMU sync, floor-line heading correction |
| `landmark_localization.py` | gate/unique-landmark anchors and corrections |
| `task_perception*.py` | balls, overhead drums, mat coverage, Surfacing-Square markers |
| `acoustic_node.py` / `acoustics.py` | pinger detection, bearing, drum association |
| `mission_fsm.py` | mission state machine (tested without ROS) |
| `planner_node.py` / `planning.py` / `guidance.py` | world view, obstacles, braking-trajectory collision check, A*, holds with reasons |
| `controller.py` | single motion authority: ramps, depth, e-stop, descent limits |
| `manipulator_node.py` / `vehicle.py` | claw supervision, vehicle/claw geometry |
| `comms.py` / `comms_node.py` / `send_flare_order.py` | order frames, receiver, operator tool |
| `scripted_motion.py` | module-test motion source (localization mode) |
| `underwater_optics.py`, `water_effects_node.py` | simulated camera in water (simulation only) |
| `ahrs_model.py`, `imu_error_model.py` | simulated AHRS errors (simulation only) |
| `floor_heading.py`, `floor_model.py`, `floor_prior_node.py` | heading from floor lines; floor plane from depth + pool survey |
| `scenario.py`, `environment.py` | randomized legal layouts, world generation, per-run environment |
| `sim_sensors.py`, `sim_topside_modem.py`, `sensor_fault_injector.py`, `gz_py_bridge.py` | simulated sensors, top-side modem, faults, Python bridge (simulation only) |
| `evaluation_node.py` | referee (physical outcomes, simulation truth) |

## Scripts

`run_missions.py` (batches), `batch_report.py` (competition metrics),
`analyze_runs.py` (mapping/localization vs truth), `mission_recorder.py`,
`check_autonomy.py` / `check_ros_runtime.py` (structure + runtime contracts),
`check_thruster_chain.py` (hardware chain in loopback), `benchmark_components.py`,
`vo_bench.py` / `record_vo_sequence.py`, `calibrate_colour.py`, `detect_pinger_wav.py`,
`detect_shapes.py`, `show_detections.py` (detector boxes drawn on the camera images),
colour model tools `collect_colour_samples.py` / `fit_colour_model.py` / `check_colour_model.py`,
`colour_dataset/` (labelled simulator views for the colour step, docs/VALIDATION.md §4.4),
build/run helpers (`build_autonomy.sh`, `run_*.sh`, `setup_*.sh`).

## Kept / modified / removed / added in v3.1

* **Kept**: original simulator and manager (unchanged), messages, Gazebo plugins,
  the v3.0 autonomy architecture (one planner, one controller, truth isolation).
* **Modified**: see docs/CHANGES.md (v3.1 section) — every change is listed with its reason.
* **Removed**: nothing. (Old dev artifacts like `*.pyZone.Identifier` and
  `auv_brain.py.bak_*` in the original packages are the user's files and were left
  in place.)
* **Added**: auv_hardware, auv_bringup, firmware/, the simulator realism layer,
  documentation listed in README.
