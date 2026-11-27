# Validation record

The current 2.4 gate-post update and its limits are described in
[GATE_CROSSING_FIX.md](GATE_CROSSING_FIX.md). Eight image/scan/planner callback
trials are in `validation/gate_traversal_benchmarks.json`.

The 2.3 object-measurement update and its limits are described in
[LANDMARK_LOCALIZATION.md](LANDMARK_LOCALIZATION.md). Its four image/PnP/message
trials are in `validation/landmark_recovery_benchmarks.json`; the current motion
report is `validation/motion_semantic_benchmarks.json`.

124 automated checks passed: 100 autonomy/core/ROS-contract checks and
24 detector/colour/interface checks. Actual transcripts are in validation/.
70 original non-detector source/asset files match the supplied archive
byte-for-byte. Original pool appearance, robot body and original controller/FSM
source are preserved; advanced capabilities use added packages/launch/robot files.

Motion update 2.1.0 adds the regression and nine synthetic closed-loop trials
described in [MOTION_OPTIMIZATION.md](MOTION_OPTIMIZATION.md). The new report is
`validation/motion_benchmarks.json`; it is not native ROS/Gazebo validation.

Update 2.2.0 adds measured local-image reference recovery. Four deliberately
fault-injected synthetic image trials are recorded in
`validation/localization_recovery_benchmarks.json`; rejection and map-revision
regressions were included in the 92 checks at release 2.2. See
[LOCALIZATION_RECOVERY.md](LOCALIZATION_RECOVERY.md) for limits and the supplied
runtime diagnosis. Native ROS/Gazebo and the actual tiled floor remain untested.

## What was executed

- Actual TorchScript model output-shape/inference and colour cases.
- Actual KLT flow on a translated texture image.
- Measured-plane geometry with translation, rotation, slope and noise.
- Raw ultrasound waveform detection, wrong-frequency/noise/continuous-tone rejection.
- Motion-baseline acoustic triangulation and visual-red-drum association.
- A*, occupancy updates, complete-braking local trajectory checks, orange protection.
- Mission crossing/feedback guards and camera field-of-view checks.
- ROS-node constructors and a VO -> localizer -> planner message flow using
  message stand-ins. This is not ROS middleware execution.
- Source/shell/XML/YAML parsing, camera and hydrophone transforms, truth isolation.

## Synthetic component results (limited scope)

Three noisy 2D control simulations reached their goals, with minimum hull
clearance of 0.164 to 0.183 m. The first command
change occurred around 1.43–1.47 m for a 1.50 m observed-data trigger because of
sampling and measurement noise. These are component tests, not rendered Gazebo
collision/mission trials or assurances about a physical vehicle.

The acoustic benchmark contains 315 generated four-channel pulse cases across
stated noise/echo conditions; accepted-bearing angular RMSE was
0.16–1.36 degrees for the modeled delayed echo. Noise-only
false detections: 0/100 generated windows. This does not establish real receiver
accuracy or immunity to closely overlapping multipath. The exact generator,
parameters, cases and scope are in scripts/benchmark_autonomy.py and the JSON.

The 22.2 m visual geometry trials use generated, perfectly associated static
feature projections, perfect attitude, pixel noise, and noisy analytical floor
ranges. Their millimetre-scale residuals test algebra/scale/sign consistency;
they are NOT a prediction of camera VO accuracy in Gazebo or a real pool.
The separate KLT test exercises image tracking only on a simple translated image.

## What remains unmeasured

- Native ROS interface generation, DDS delivery and full launch on ROS 2 Humble.
- Gazebo sensor rendering/topic/frame behavior and complete randomized missions.
- Runtime FPS/latency, full-pool VO drift, sonar false echoes and physical contacts.
- Optional OpenVINS C++ build/initialization.
- Real-pool detector AP, colour reliability, hydrophone calibration and localization.
- Actual manipulator/ball/golf-ball task success.

build_autonomy.sh runs native ROS imports, generated message-binding checks,
installed model/robot checks and bridge-package checks on the target computer
after its build. Those checks cannot be executed in this environment, which
has no ROS/Gazebo installation.

## Acceptance procedure on your WSL simulator

1. Build in the working Humble/Harmonic environment; keep the build/runtime
   preflight checks enabled. Start one autonomy launch with seed:=23.
2. Verify all three ranged camera streams and /localization/status are fresh.
3. Log /evaluation/localization. Confirm metric scale without fitting it to truth.
4. Inspect /planner/events first avoidance distance and /planner/status surface
   clearance. Check for contacts in the simulator; proximity alone is not proof.
5. Verify bearing/estimate baseline and red-drum choice after acoustic/visual
   association. Compare to the private scenario record ONLY for evaluation.
6. Record with scripts/record_autonomy.sh. Repeat fixed seeds, then fresh seeds,
   and stress texture, lighting, delay, dropouts and acoustic_reflection.
7. Establish measured acceptance thresholds for collision rate, localization
   error, task completion and compute latency before relying on hardware control.
