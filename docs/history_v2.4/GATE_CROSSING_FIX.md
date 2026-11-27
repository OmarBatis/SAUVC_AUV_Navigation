# Gate crossing and late landmark acquisition: 2.4.0

The latest supplied run has a different dominant hold from the earlier run:
`no collision-free braking trajectory`, with XY standard deviation still
0.480-0.518 m, below the 0.600 m planner limit. All landmark counts remain zero.
The log does not identify which obstacle rejected each trajectory. Version 2.4
adds that diagnostic rather than assuming every rejected path is a gate post.

Two code defects were reproduced. The 0.4 m anchor-initialization cutoff can
expire before a usable close-up gate observation arrives. Separately, when
the gate leaves the camera field of view, increasing relative uncertainty can
inflate the retained posts until their padded exclusion zones overlap. A
stationary robot then has no admissible trajectory even without a real contact.
The regression reproduces this at the supplied 0.475 to 0.518 m covariance
growth. It is a reproducible code failure, not proof of the user's exact blocker.

## Install

Stop the previous launch with Ctrl+C. Extract the latest cumulative
`SAUVC_Motion_Optimization.zip` into the folder containing `src` and `scripts`,
replacing files. It includes the earlier 2.1, 2.2 and 2.3 changes. Start a new
attempt so no old tracks or covariance remain in memory:

```bash
cd /home/oasb/SAUVC_AUV_Navigation/SAUVC_AUV_Navigation
bash scripts/build_autonomy.sh
bash scripts/run_autonomy.sh seed:=23 rviz:=false
```

In another terminal:

```bash
bash scripts/diagnose_autonomy.sh --seconds 90
```

`gate geometry=gate_sonar_posts` means that a measured post pair refreshed the
opening. `landmarks=1` indicates an initialized immutable anchor. `updates` need
only increase when a repeat observation is more certain than current odometry;
zero corrections alone does not mean a healthy estimator has failed.

The diagnostic now includes the nearest inflated obstacle label, its padded
clearance, and the number of collision-free candidate trajectories. A negative
padded clearance means overlapping uncertainty/hull margins, not confirmed
physical contact. The complete JSON is still saved in `runs/diagnostics_*.json`.
It records gate geometry age, sonar matching reasons and per-trajectory margins.

## Changes

Anchor admission uses `pose_variance + 2 * observation_variance < 0.6^2`.
Observation variance includes camera/range and yaw uncertainty. Three consistent
observations are still required, and odometry must be tracking. The anchor
inherits the full pose and measurement variance; initialization does not change
the pose or shrink its covariance. This admits a useful close-up observation
at the reported 0.475 m while rejecting one whose inherited uncertainty leaves
no budget for a future observation. Already excessive uncertainty cannot create
a trusted anchor.

A gate acquired structurally by camera can subsequently be measured using the
existing obstacle scan. The matcher requires two distinct compact returns near
the predicted posts, the known 1.5422535 m span, consistent orientation, a
near-level vehicle and the correct depth slice. Two successive pairs must agree.
The prediction selects correspondences; measured ranges determine the new
center and normal. Missing, ambiguous, stale or inconsistent pairs supply no
measurement. The last structural camera association expires after 20 seconds.
Sonar corrections can then use the same immutable landmark path as camera PnP.

The known simulated post radius is 0.025 m. Ranging covariance includes a full
post radius, range noise and scan angular quantization; the pair covariance is
inflated to cover post orientation effects. The matcher accepts angular spacing
of at most 3 degrees. Hardware needs calibrated range geometry and appropriate
post-size/noise settings before this measurement model can be used there.

Fresh measured geometry refreshes the planner's relative opening covariance.
During observation gaps, incremental odometry uncertainty still accumulates.
Approximate or delayed gate boxes cannot overwrite precise tracked post
geometry or refresh its timestamp. Sonar observations retain the same tracked
gate identity. The raw scan remains in every normal braking/collision check.

The planner's 0.6 m global localization limit, hull radius, clearance margin,
full braking rollouts and freshness guards are unchanged. No scan returns are
masked, no variance is capped, and no randomized layout or simulator position
enters perception, localization or planning. The original pool and controller/FSM
source are unchanged.

## Validation

124 checks passed: 100 autonomy/core/message checks and 24 detector checks.
Regressions cover inherited uncertainty at late initialization, actual scan
geometry before/inside/after crossing, missing posts, wall rejection, wrong
span/orientation, stale data, delayed boxes, real obstacle holds and localization
recovery at the unchanged limit.

Eight synthetic closed-loop trials use actual camera keypoint/PnP callbacks,
181-beam scans with 1 cm generated range noise, actual localizer/estimator/planner
callbacks and an acceleration-limited velocity plant. Four start crossing with
0.475 m reported uncertainty; four inject 0.634 m after the late anchor exists.
All eight clear the full gate corridor. Injected high-uncertainty cases briefly
hold until repeat measurements verify a correction. None reports a collision
trajectory rejection in this unobstructed test geometry.

`validation/gate_traversal_benchmarks.json` contains assumptions and results.
These trials use supplied detections and pose/covariance inputs; they do not run
the neural detector or the floor VO process. Seeds vary measurement noise, not
gate layout. The separate nine gate/drum/acoustic motion regressions and four
image-only landmark regressions also pass. Native ROS/DDS, Gazebo rendering and
physics, randomized complete missions and real-pool accuracy remain unmeasured.
