# Localization recovery update 2.2.0

The latest update adds an object-measurement path for scenes where these floor
references cannot match. See [LANDMARK_LOCALIZATION.md](LANDMARK_LOCALIZATION.md).

The supplied runtime status explains the stop: estimated XY standard deviation
was 0.697 m, above the configured 0.600 m limit. The planner reported
`localized: false` and commanded zero velocity. Flare avoidance was inactive.
This standard deviation is an uncertainty estimate, not the distance to the
gate or a measured position error. Ground-truth error was not supplied.

The previous estimator increased uncertainty after every tracking update or
failure, with no position-reference correction. Once above the limit, even
restored frame-to-frame tracking could not reduce it. The old diagnostics also
called a non-coasting estimator "tracking", even when that estimator reported
failure. Both behaviors are addressed by this update.

## Apply the update

Stop the current launch with Ctrl+C. Extract the updated cumulative
`SAUVC_Motion_Optimization.zip` directly into the project folder containing
`src` and `scripts`, replacing files. It includes the earlier 2.1 motion fixes
and the new 2.2 recovery files. Rebuild and start a fresh simulated attempt:

```bash
cd /home/oasb/SAUVC_AUV_Navigation/SAUVC_AUV_Navigation
bash scripts/build_autonomy.sh
bash scripts/run_autonomy.sh seed:=23 rviz:=false
```

No new dependencies are required for an existing advanced installation.
The full project archive contains the same update for fresh installations.

## What changed

- The estimator retains at most 12 local image references with their original
  pose, measured plane, pressure height and uncertainty.
- ORB descriptors are matched using mutual Hamming-ratio checks. At least 40
  spatially spread matches, a dominant planar homography, compatible measured
  surface normals, metric translation and pressure-height checks are required.
- High uncertainty or a large correction requires confirmation on two images.
  A verified reference supplies a relative position measurement and propagates
  the reference uncertainty; repeated matches do not erase that uncertainty.
- Corrections above 8 cm publish `/localization/revision`. The planner, semantic
  map and acoustic map discard old evidence and briefly stop while rebuilding.
  Navigation-demo mode reacquires the gate or acoustic target. Physical-task
  mode pauses at IDLE for inspection rather than repeating an actuator action.
- VO path visualization is limited to 600 poses at 1 Hz, instead of publishing
  a growing 3000-pose message at camera rate. Odometry retains its image rate.
- Diagnostics distinguish estimator failure, stale data and excessive
  uncertainty, and report reference-match progress and the actual command.

The planner's 0.6 m threshold is unchanged. Unrelated, ambiguous or geometrically
inconsistent images cannot clear the stop. There is no ground-truth pose input,
command-integrated pose, automatic covariance cap, or blind covariance reset.
The local map origin is retained during verified image corrections.

## Check the next run

In a second terminal:

```bash
bash scripts/diagnose_autonomy.sh --seconds 30
```

The output includes `xy std`, the actual VO reason and recovery reason. Raw
`/localization/status` adds `keyframes`, `recovery_inliers`, `recovered`,
`correction_m` and `map_revision`. A higher revision during the mission
indicates that maps were cleared for a verified position correction.

The front-camera age of 0.72 s in the supplied status is also close to its
0.8 s timeout. For lower display load, run with `rviz:=false show_window:=false`.
This is a performance option; it does not relax measurement checks.

## Limits and validation

92 automated tests passed, including the supplied 0.697 m uncertainty case,
unrecognized texture, ambiguous descriptors, inherited reference uncertainty,
pressure inconsistency and map invalidation after a pose correction. Four
synthetic image trials deliberately inject high covariance and an 18 cm pose
bias, then revisit a distinctive random texture. All four recover through
accepted image measurements. Their exact scope and host compute times are in
`validation/localization_recovery_benchmarks.json`.

These are synthetic image and callback checks, not a run of the user's Gazebo
scene. They do not calibrate actual uncertainty or prove that the real tiled
floor has enough distinctive features. A featureless, repetitive, obscured or
unseen surface can prevent recovery; the vehicle then continues to hold.
This is bounded local reference recovery, not a global SLAM backend, global
loop optimization, or a guarantee of competition performance. Cumulative
reference uncertainty can still exceed the limit along a long trajectory.

OpenCV implementation references:
- https://docs.opencv.org/4.x/dc/dc3/tutorial_py_matcher.html
- https://docs.opencv.org/4.x/d1/de0/tutorial_py_feature_homography.html
