# Localization

## Estimator (`visual_estimator`, `auv_autonomy/sonar_vo.py`)

Plane-assisted metric visual odometry from the down camera:

1. Features (per-cell non-maximum suppression of the minimum-eigenvalue score,
   floor relative to the image median so a bright ball or rim cannot suppress
   faint floor texture) inside a mask that removes fixed robot structure and the
   claw when extended.
2. KLT tracking seeded by a prediction from the previous measured velocity and the
   IMU rotation; shallow pyramid refinement.
3. Each tracked pixel is back-projected onto the floor plane fitted to the
   bottom-range returns (RANSAC; slope allowed — the original pool floor is
   sloped). Metric translation = robust consensus of the per-feature
   displacements with the IMU attitude.
4. Gates: per-feature innovation against the prediction, periodic-texture
   ambiguity (tile period estimated from the image autocorrelation), a
   zero-motion test (static clusters while the vehicle is known to move), a
   minimum inlier count.
5. Depth (Z) comes from the pressure sensor; yaw/roll/pitch from the IMU.

Never used: commanded velocity, the floor depth prior of the simulator, any
simulator pose or layout. The estimator is local VO with landmark re-anchoring,
not loop-closing SLAM and not tightly coupled VIO.

## Covariance (what σ means)

`σ²_xy = P_ref + P_random + P_outage + (k_sys · distance_since_reference)²`

* `P_random`: standard error of the inlier mean per frame, inflated for correlation;
* `k_sys = hypot(vo_scale_error, vo_heading_error)` (1.5 % and 1.0 % per metre by
  default) — systematic error grows with distance travelled, not with time;
* gaps (dropped/late frames): growth by the velocity uncertainty times the gap plus
  a physical acceleration bound (0.40 m/s²);
* `P_ref`: uncertainty of the current reference (start, landmark anchor).

The odometry covariance is the ABSOLUTE uncertainty (used for wall priors and
map-level decisions). Obstacles measured relative to the vehicle use their own
relative covariance; the planner does not inflate a gate post by the vehicle's
absolute σ.

## States and failure handling

`/localization/status.tracking_state`: `tracking` (valid measurement), `coasting`
(≤ 0.5 s on the last MEASURED velocity, only after at least one valid
measurement), `lost`. The planner holds horizontal motion when not tracking,
except for manipulation servoing on a fresh relative fix (rim / ball), which does
not need odometry. Stale image (> 2 s), stale depth (> 1 s), IMU not covering the
frame time (wait ≤ 0.3 s on the node clock), unsynchronised bottom ranges
(> 0.12 s) and an unusable plane are reported as the reason.

## Re-anchoring

* Unique static landmarks (gate, orange flare, coloured flares) observed with
  stable, confident camera-relative measurements are frozen as anchors; later
  observations constrain the pose relative to them
  (`landmark_localization.py`). Corrections increment `/localization/revision`
  so consumers re-anchor.
* Local image keyframes (`keyframes.py`) recover from short tracking loss
  relative to a stored reference; they are not absolute fixes.

## Known weak spots (measured, see docs/VALIDATION.md)

* Uniform surfaces (the green target mat) give few features: σ grows and the
  error grows with it (≈ 0.5 m after a minute over the mat in the mission runs).
  Manipulation therefore servos on relative fixes, and zone-exit and track
  association account for the drift.
* Periodic tiles at low frame rate can alias; the CI camera profile keeps the
  down camera at 15 Hz for this reason.
* A plain (untextured) floor makes VO invalid; the vehicle then holds — the
  stress scenario `low_texture` checks that it does not move on invented pose.

## Optional OpenVINS

`odometry:=openvins` runs the vendored OpenVINS (GPL) with the simulation
configuration in `config/openvins_sim/`. Its C++ build and initialisation were
NOT verified in this release; it needs a real camera–IMU calibration on the
vehicle (`hardware.launch.py odometry:=openvins vio_config:=<file>`). External
odometry (e.g. a DVL-aided filter) can be used with `odometry:=external` by
publishing `/localization/odom` and `/localization/valid`.

## v3.1: heading, AHRS drift and the low-cost floor model

* **Odometry frame**: origin at the start position, axes along the pool. The VO
  rotates the AHRS heading by a correction δ estimated from straight floor lines
  (`floor_heading.py`): long line segments in the down image (Canny + Hough, claw
  masked) are projected onto the floor with the current heading; lane stripes and
  tile joints should point along 0°/90°, so the residual folded to ±45° is the
  heading error. A 1-D Kalman filter (process noise 0.1°/√s, measurement σ 1.5°,
  gate 6°, ≥ 3 agreeing lines, no updates while > 5 % of the image is the mat)
  updates δ at 5 Hz. In simulation it removes the ±3° start-heading error and the
  AHRS drift (±0.35°/min nominal); status fields `heading_correction_deg`,
  `heading_std_deg`, `floor_lines_accepted/rejected` on `/localization/status`.
* **Without bottom sonars** (`suite:=low_cost`): `floor_plane_prior` publishes the
  floor plane from the pressure depth, the AHRS tilt and a surveyed depth profile
  along the pool axis (`floor_profile_x/_depth`), with the same message the
  bottom-ranging sonars would publish, so the VO, the ranging and task perception
  run unchanged.
* **Uncertainty to the planner**: `/localization/odom` covariance (XY from the VO
  model, yaw from the heading filter) and `/localization/status` (tracking /
  coasting / lost). Above `max_localization_std` the planner slows down and inflates
  wall priors; stale or lost odometry stops motion except for relative visual
  servoing during manipulation.
