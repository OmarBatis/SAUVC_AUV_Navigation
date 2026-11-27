# Calibration (required before any pool use)

Simulation values are exact by construction; none of them is a calibration of
real hardware. Everything below must be measured on the vehicle.

## 1. Cameras (intrinsics) — front, back, down, up

* Record a checkerboard / ChArUco board **underwater** (refraction through the
  housing port changes the focal length and distortion; a dry calibration is
  wrong underwater). Use `camera_calibration` (ROS) or OpenCV; flat ports usually
  need `rational_polynomial`.
* Publish the result on `/<cam>/camera_info` (K, D, distortion_model). The nodes
  reject unknown distortion models and image/CameraInfo size mismatches.

## 2. Camera and sensor extrinsics

* `config/cameras.yaml`: `<cam>_rotation` (row-major base→optical rotation) and
  `<cam>_mount` (optical centre in `base_link`, metres). Keep the URDF in sync;
  `python3 scripts/check_autonomy.py` checks the simulated robot.
* Down camera ↔ bottom-range sensors: the bottom points must be expressed in
  `down_camera_optical_link` (`/sensors/bottom_points`). Verify by holding the
  vehicle level at a known altitude over a flat floor: the fitted plane distance
  must equal the measured altitude within 1–2 cm.
* Hydrophones: `config/acoustics.yaml` positions (base_link, m) in channel order,
  `channel_phase_offsets_rad` from a bench test (same signal into all channels or
  a pinger at known bearings), `sound_speed_m_s` from pool temperature.
* IMU: orientation must be gravity-aligned; yaw drift matters for VO heading
  (`vo_heading_error`). Verify the IMU frame equals `base_link` or add the
  rotation in the driver.

## 3. Camera → tool (claw) alignment

* Measure the claw stage axis and the cage centre in `base_link`
  (`vehicle.py`: `CLAW_AXIS`, `TCP_IN_STAGE`, `CLAW_TRAVEL`, finger tip
  geometry) from CAD, then verify optically: with the vehicle on a stand above a
  flat target, extend the claw to known extensions, mark the cage centre on the
  target and compare with `project_tool()` in the down image. Residual < 1 cm at
  the drop extension.
* Joint zero / limits: extension 0 = fully retracted; finger 0 rad = closed cage,
  0.75 rad = open (scale the finger command in the driver if the servo differs).
* Palm presence switch: set the threshold so that a seated ball reads true and a
  ball 1 cm out of the cage reads false.

## 4. Colour (detector and task perception)

* **Colour after YOLO (`colour_method: water_contrast`, the default)**. The shipped model
  `src/object_detection_auv/object_detection/config/colour_model.json` was fitted on SIMULATOR views
  (its `provenance` field; the detector logs it at start-up). Its features are ratios of the object
  to the water beside it, which cancel camera gain, exposure and white balance, but real paint, real
  water and your camera are not the simulator's: refit it in your pool and check it before trusting it.
  1. With the vehicle's own camera and driver settings (lock white balance and exposure if the
     driver allows it; never correct the frames afterwards), film each task object ALONE in view:
     yellow, red and blue flare, the orange flare, the red and the blue drum — from 1 to 8 m, from
     several sides, at the depths the vehicle uses. Film the empty pool too (walls, lane lines, gate,
     mat): the `background` class.
  2. Two sessions (another day, time or part of the pool): one to fit, one to check.
  3. Frames: `ffmpeg -i yellow.mp4 -vf fps=3 frames/yellow_%04d.png`; labelled YOLO boxes:
     `python3 scripts/collect_colour_samples.py frames/yellow_*.png --shape Flare --label yellow >> fit.jsonl`
     (one call per object, `--shape Drum` for drums, `--label background` for the empty pool; same
     for the second session into `check.jsonl`).
  4. Fit: `python3 scripts/fit_colour_model.py fit.jsonl -o pool_colour_model.json`.
  5. Check on the other session: `python3 scripts/check_colour_model.py check.jsonl --model pool_colour_model.json`
     (right / unknown / WRONG per object; exit status 1 on any wrong colour). Many `unknown` far
     away is expected; wrong colours are not — add footage of the confused objects and refit.
  6. Use it: `colour_model:=/path/pool_colour_model.json` on `robot.launch.py` / `simulation.launch.py`
     (detector and task perception). `colour_method:=hue_ranges` returns to the v3.1 hue votes.
* Detector colours with `colour_method: hue_ranges`: `src/object_detection_auv/object_detection/config/colour.json`
  — sample each prop under pool lighting:
  `python scripts/calibrate_colour.py --image frame.jpg --label red --roi x,y,w,h --output pool_colour.json`
* Task perception (`task_perception.py` `DEFAULT_CONFIG`): payload-ball HSV range
  (the ball colour is the team's choice — pick one that is absent in the pool),
  golf-ball value/saturation limits, mat green range, Surfacing-Square marker blue
  (keep its saturation band clear of the pool walls and lane lines — in the
  simulator the markers are at S ≈ 190 and the paint at S = 255, hence the cap
  of 240), drum red/blue ranges for the overhead fit.

## 5. Vehicle model used by the planner and controller

* `vehicle.py`: hull length / width / height, lowest point with the claw, claw
  travel. `config/autonomy.yaml`: `braking_acceleration`, `forward_acceleration`,
  `yaw_acceleration` (measure stopping distance from 0.35 m/s), `sensor_latency`
  (camera exposure → command at the thrusters), `clearance_margin`.
* Thruster mixer: `/cmd_vel_ramped` (body surge / sway / heave / yaw rate) to
  thruster forces is vehicle-specific and lives in the hardware driver.

## 6. Arena prior

`config/autonomy.yaml` `arena_*` entries (gate line, flare band, target-zone
centre/size, square region, qualification gate) are in the START frame: measure
them from the published arena diagram / on-site layout relative to the start
position and heading. They are search priors only; every object is localized
from perception before it is used.

## 7. VO error model

`vo_scale_error` (per metre) and `vo_heading_error` should be fitted from pool
runs against a ground reference (e.g. measured tape lines or a surveyed start
and gate). Too small values make the planner over-confident. Too large values
are safe but costly: σ grows with distance travelled, and above
`max_localization_std` (0.6 m) the vehicle slows down and the start-frame wall
priors are inflated by 2σ (a wall the sonar currently sees is used instead). The
defaults (1.5 % and 1.0 % per metre) were chosen conservatively; in the
simulated missions here the resulting covariance was several times larger than
the actual error (mean NEES ≪ 2, docs/VALIDATION.md), so the defaults are an
upper bound, not a calibration. Fit them on the real vehicle: drive known
straight legs of 10–20 m (several headings, over the textured floor and over the
mat), record `/localization/odom` against the tape reference, and choose the
values for which ≈ 95 % of the end-point errors fall inside 2σ.

## 8. v3.1 additions

* **Pool floor survey** (low-cost suite): with the vehicle (or the depth sensor on a
  pole) at ≥ 5 stations along the pool axis from the starting zone, record floor
  depth; enter `floor_profile_x` (distance from the start position, odometry x) and
  `floor_profile_depth` in `auv_bringup/config/robot.yaml`. Check: `/sensors/altitude`
  vs. a tape measure at three stations.
* **Floor-line heading**: in the pool, hold the vehicle still over lane stripes and
  rotate it by hand ±10°: `heading_correction_deg` must follow within ~1°. If the
  pool has no lines, set `floor_heading_enabled: false`.
* **AHRS**: power up stationary (gyro bias), measure heading drift over 10 min on
  the bench (target ≤ 0.5°/min).
* **Colour constancy** (`hue_ranges` only; `water_contrast` reads the raw frame): on pool footage
  compare colour decisions with `white_balance: gray_world` vs `none`; prefer locking the camera's
  white balance and exposure if the driver allows it (consistent colours between runs).
* **Hydrophones, thrusters, claw servos**: ACOUSTICS_HARDWARE.md, THRUSTERS.md,
  MANIPULATION.md.
