# Simulation → real vehicle

The vehicle software (every node in `auv_autonomy` except the simulation-only ones
below, plus `auv_hardware`) is the same executable with the same topics in both
worlds. Only the producers of sensor topics and the consumer of the motion command
change. Simulation truth reaches only the simulated sensors and the referee
(`scripts/check_autonomy.py` and the contract tests enforce it).

## Module by module

| Module | Simulation input | Real-robot input | Topic (identical) | What to do on the vehicle |
|---|---|---|---|---|
| Front / down / up / back cameras | Gazebo render → `water_effects` (water optics, exposure, white balance, noise, blur, bubbles) | USB UVC cameras (`v4l2_camera`) | `/<cam>_camera/image_raw`, `/camera_info` | underwater intrinsic calibration (checkerboard in water), mounts in `config/cameras.yaml` |
| IMU / AHRS | Gazebo IMU → `imu_error_model` (heading drift, tilt bias, noise) | BNO085 (ROS driver) | `/imu/data` (orientation ≥ 100 Hz) | mount alignment, gyro bias at power-up (vehicle still) |
| Heading | IMU + floor-line correction (VO node) | same | `/localization/odom` orientation | check that the pool floor has lane stripes / tile joints; else `floor_heading_enabled: false` |
| Depth | `simulated_sensors` (truth + 3 mm noise) | MS5837 on the STM32 hub → `stm32_bridge` | `/depth_sensor` (m, positive down) | surface zero: first 2 s at the surface; water density 997 kg/m³ |
| Floor plane (VO scale, prop ranging) | bottom sonars (`suite:=reference`) or `floor_plane_prior` (`suite:=low_cost`) | `floor_plane_prior` with the surveyed pool profile (or a Ping2 driver) | `/sensors/bottom_points`, `/sensors/altitude` | survey the pool depth (CALIBRATION.md) |
| Obstacle sonar | `simulated_sensors` scan (reference suite only) | none by default (optional Ping360-class driver) | `/sensors/obstacle_scan` | `require_obstacle_sonar: false` without one |
| Hydrophones | `simulated_sensors` 4-ch PCM (multipath, interferers) | piezo array + STM32G474 → `hydrophone_driver` | `/acoustics/pcm` | geometry + phase calibration (ACOUSTICS_HARDWARE.md) |
| Flare-order link | `sim_topside_modem` (after the referee's Navigation event) | 38 kHz OOK from the start zone, decoded on the hydrophone board | `/comms/modem_rx` → `/mission/flare_order` | operator sends the order after Navigation |
| Detector + colour | same node (YOLO weights, water-relative colour model fitted on simulator views) | same | `/perception/*` | collect pool footage, refit and check the colour model (docs/CALIBRATION.md §4), retrain the detector on real + water-augmented images |
| Mapping, VO, planner, FSM, controller | same | same | — | parameters only (autonomy.yaml) |
| Thrusters | `/cmd_vel_ramped` → Gazebo VelocityControl (kinematic) | `thruster_manager` → `stm32_bridge` → STM32 → ESC | `/cmd_vel_ramped` | geometry, thrust curve, drag gains (THRUSTERS.md) |
| Claw | Gazebo joints + caging gripper plugin | servos via the hub (`claw_servo_driver`), presence switch on the hub | `/claw/*_cmd`, `/joint_states`, `/claw/presence` | servo calibration (MANIPULATION.md) |
| Kill switch / e-stop | `/mission/estop` topic | hardware power cut + hub ESTOP → `/mission/estop` | `/mission/estop` | test every session |
| Battery / leak | — | hub status | `/hardware/battery`, `/hardware/status` | low-battery threshold in firmware |

## Simulation-only processes (never launched on the vehicle)

`gazebo`, `gz_py_bridge`/`ros_gz_bridge`, `simulated_sensors`, `water_effects`,
`imu_error_model`, `sim_topside_modem`, `sensor_fault_injector`,
`evaluate_autonomy` (referee). `robot.launch.py` cannot start any of them.

## What the simulator does NOT transfer (validate on the vehicle)

* Detector accuracy on real footage: the weights were trained on the user's data;
  under the simulated water the detection range drops (gate ≈ 7 m instead of
  12 m). Retrain with real pool images and water-augmented renders.
* Vehicle dynamics: the Gazebo vehicle follows velocity commands kinematically
  (with the controller's acceleration limits); real thrust, drag, currents and
  thruster saturation are only modelled in `auv_hardware` and must be identified.
* Acoustic propagation: the image-source multipath model is a simplification of
  a reverberant pool.
* Lighting: the water model randomizes light level, shadows and caustics, but
  real sun glint, reflections from the surface and the pool's real colours differ.
* Timing on the vehicle computer: the stack ran in simulation at 0.27–0.35× real
  time on 2 CPU cores; latencies on a Jetson must be measured (`/perception/heartbeat`,
  `/planner/status`).
