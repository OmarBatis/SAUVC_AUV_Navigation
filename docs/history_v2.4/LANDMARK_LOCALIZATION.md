# Landmark-aided localization update 2.3.0

Historical release notes. The current 2.4 admission rule and measured sonar
handoff supersede the 0.4 m cutoff below; see [GATE_CROSSING_FIX.md](GATE_CROSSING_FIX.md).

The latest supplied run remained in CROSS_GATE because XY uncertainty exceeded
0.6 m while every floor-reference match was rejected. Frame-to-frame tracking
alone cannot correct accumulated position uncertainty. Version 2.2's floor
recovery did not resolve that scene.

Version 2.3 adds a separate measurement path from the gate and distinct flare
colours. Gate PnP hypotheses are refined before the existing reprojection,
depth and upright checks. The planner's 0.6 m limit is unchanged.

The image cache now covers the full accepted detector delay. Previously,
15 frames at 30 Hz covered only about 0.5 s, so a 0.7 s delayed detection could
lose its source image and fall back from structural PnP to approximate ranging.
An image/message regression checks this delayed case.

## Install and start fresh

Stop the old launch with Ctrl+C. Download the latest cumulative
`SAUVC_Motion_Optimization.zip` and extract into the folder containing `src`
and `scripts`, replacing files. Earlier 2.1 and 2.2 changes are included.

```bash
cd /home/oasb/SAUVC_AUV_Navigation/SAUVC_AUV_Navigation
bash scripts/build_autonomy.sh
bash scripts/run_autonomy.sh seed:=23 rviz:=false
```

A fresh attempt is required. A new landmark is initialized only while XY
standard deviation is at most 0.4 m; an already uncertain pose cannot create a
trustworthy position fix. No new dependencies or model training are required.

Run in another terminal:

```bash
bash scripts/diagnose_autonomy.sh --seconds 90
```

Near the gate, inspect `landmarks`, `updates` and the landmark reason. The
expected accepted sequence is `confirming initial landmark gate`, `anchored
gate with inherited uncertainty`, then `verified landmark correction gate`.
A floor-reference rejection can remain visible because object measurements
are a separate path. If no anchor appears, the reason reports confidence,
range/attitude uncertainty or structural-PnP rejection. Rejection is not success.

## Measurement and uncertainty handling

- `/perception/landmark_measurements` contains metric body-frame camera
  geometry/covariance, never coordinates from the live global target map.
- Three consistent observations initialize an immutable landmark from a
  trusted odometry pose. Its original position and uncertainty remain fixed.
- Later observations constrain the vehicle position relative to that object.
  Corrections require consecutive agreement, acceptable covariance,
  orientation and pressure-height consistency.
- Camera ranging and the existing 0.005 rad² yaw-error floor are propagated.
  Reference uncertainty is inherited; repeated observations cannot make the
  initial coordinate origin arbitrarily precise.
- Delayed measurements apply an offset to the current trajectory rather than
  placing the robot at an old image pose. Pose history is rebased consistently,
  and stale/duplicate messages are rejected.
- Large corrections clear affected semantic, sonar and acoustic maps using the
  existing revision mechanism. Demo mode reacquires the task. Physical-task
  mode pauses rather than repeating an actuator request.
- Fresh validated gate observations refresh the committed opening's relative
  covariance. Shared absolute-origin uncertainty must not continually inflate
  newly measured posts as independent obstacles.

Default unique labels are gate, orange_flare, red_flare, yellow_flare and
blue_flare, matching the generated scene. Repeated red drums are excluded.
Duplicate observations of one label in a frame are rejected. Hardware use must
restrict `localization_landmark_labels` to actually unique, static objects.
This is an association assumption, not an object-ID sensor or proof that
colour classification is always correct.

The initial pose and calibration remain uncertain. These are corrections in
the local odometry frame, not known absolute pool coordinates. No randomized
layout, pinger identity, commanded velocity or simulator pose enters this path.
Poor measurements leave the hold active. Missed anchor initialization, long
observation gaps and calibration errors can still prevent recovery.

## Validation scope

108 automated checks passed: 84 autonomy/core/message checks and 24 detector
checks. Added cases cover immutable anchors, inherited/yaw uncertainty,
repeated drum classes, duplicate gates, unstable corrections, stale messages
and actual planner hold/resume at the unchanged limit.

Four synthetic trials render a known-size gate on a repetitive grid, run the
actual OpenCV keypoint/PnP and relative-message callbacks, inject the supplied
0.632–0.637 m covariance sequence and an 18 cm pose bias, and recover without a
floor-image match. `validation/landmark_recovery_benchmarks.json` records the
assumptions/results. These are image/callback regressions, not the user's
Gazebo scene or actual pool footage.

Motion regressions are in `validation/motion_semantic_benchmarks.json`.
Native ROS/DDS, Gazebo physics/rendering, C++ OpenVINS and real-water execution
remain unverified here. Tests do not establish real-pool error, calibrated
covariance coverage or competition success.

OpenCV pose-refinement reference:
https://docs.opencv.org/4.x/d5/d1f/calib3d_solvePnP.html
