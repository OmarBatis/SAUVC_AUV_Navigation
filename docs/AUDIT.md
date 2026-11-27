# Audit of v2.4 and what v3.0 changed

Scope: the supplied `SAUVC_AUV_Navigation.zip` (v2.4) — source, launch, config,
docs and validation files — read against the 2027.2.1 rulebook
(docs/RULES_COMPLIANCE.md). "Found by" says whether the defect was visible in
the code, or only showed up when the stack ran in Gazebo here.

## Task coverage (rules)

| # | v2.4 defect | Found by | v3.0 fix |
|---|---|---|---|
| T1 | No manipulator, physical payload ball, drum interiors or golf balls. Drop/pickup was a `/actuators/drop_ball` pulse followed by an externally published `/mission/confirmed_target`; in the default `navigation_only` mode a standoff counted as the task step | code | Caging claw (prismatic stage + 4 fingers + palm switch) in the URDF; balls with buoyancy/drag (`sauvc::HydrodynamicBody`); drums with floors and wall staves; the grasp constraint is created only after physical caging (`sauvc::CagingGripper`); release/grasp confirmed by joint + switch feedback and the down camera |
| T2 | Flare order preloaded: planner parameter `flare_sequence` defaulted to `Y-R-B`; launch argument `flare_sequence:=` | code | Order only from the comms receiver (`$SAUVC,ORDER,…*hh` frames, checksum, two-frame replacement), used only after Navigation; no default; without an order the plan is nearest-first and no order bonus is claimed |
| T3 | No golf-ball dynamics: a flare "success" was reaching a standoff | code | Golf balls rest on the rods and fall when struck; the stroke covers the flare-position uncertainty; success only when the ball, seen on top before the stroke, is no longer seen in frames where it would be visible (`FLARE_CONFIRM`); referee scores physically fallen balls |
| T4 | No qualification profile in the advanced stack | code | `profile:=qualification`: hanging gate model, pass / U-turn / pass, never surfaces; referee with the back-most-point rule and failure on contact/surfacing |
| T5 | No Surfacing Square, no square perception or bonus logic | code | Floating 2 × 2 m frame with markers 0.3 m below; up/front-camera marker fit; `ALIGN_SQUARE → ASCEND_SQUARE` keeps clear of the frame |
| T6 | Vehicle spawned 0.45 m deep; rule: placed at the surface and must submerge before leaving the 1.4 m start zone | code | Spawn at the surface; `DIVE` holds position until depth is stable; referee flags a start-zone violation |
| T7 | Pinger fixed at exactly 45.000 kHz | code | Per-layout 45 kHz ± 0.9 kHz (manual: ± 1 kHz), 9 ms pulse, 1 Hz; detector band covers the tolerance |
| T8 | Evaluator measured localization only; no scoring of physical outcomes | code | `evaluate_autonomy` referee: gate passage by the whole hull, first ball at rest in a drum, zone exit by all corners, post-exit grasp held to the end, fallen golf balls and order bonus, surfacing / square bonus, wall/floor/gate touches, §9.7 abort, timing bonus |
| T9 | Monolithic mission sequencer (`mission.py`); no explicit retries, failure paths, e-stop or fresh-attempt handling | code | `mission_fsm.py`: entry/exit evidence, timeout, bounded retries and failure transition for every state; e-stop, abort, stop, reset services |
| T10 | Navigation demo and physical mission shared one flag (`navigation_only`) | code | Separate `navigation_demo` profile that never claims a physical result |

## Localization and perception

| # | v2.4 defect | Found by | v3.0 fix |
|---|---|---|---|
| L0 | VO tracked static robot structure under the lens (hydrophone discs) and reported ~11 % of the true travel with a small covariance (rendered Gazebo sequences) | Gazebo run | Self-occlusion mask (fixed structure + extended claw); prediction-seeded KLT; static-cluster rejection while moving |
| L0b | VO covariance added per-point scatter every frame and (0.5·v_max·gap)² per late frame: a stationary vehicle exceeded 0.6 m σ within seconds and stopped on the "localization uncertain" rule | Gazebo run | Random error = standard error of the inlier mean (correlation-inflated); systematic error grows with distance travelled; gaps grow by velocity σ and a physical acceleration bound |
| L1 | Relative targets (gate posts) used the absolute pose covariance, so post obstacles grew with odometry drift and closed the opening | Gazebo run | Relative (track) covariance for obstacles; absolute covariance only for map-level decisions |
| L2 | VO accepted aliased KLT matches on periodic pool tiles (a one-period shift looks static) | Gazebo run (rendered sequences) | Prediction-gated per-feature innovation test, periodic-texture ambiguity gate, zero-motion test |
| L3 | A bright object (ball, drum rim) suppressed feature detection on faint floor texture (global quality threshold) | Gazebo run | Per-cell non-maximum suppression with a floor relative to the median score |
| L4 | Coasting allowed without any measured velocity | code | Coasting only after a measured velocity; bounded outage growth |
| L5 | Image frames replaced while waiting for IMU coverage, starving the estimator when the IMU stream lags; "stale" decided against a 2 ms future-stamp tolerance although every node's `/clock` lags the sensor stamps | Gazebo run | The oldest waiting frame is kept; the wait is measured on the node clock; sensor stamps may lead the node clock by ≤ 0.25 s |
| L6 | Drums ranged from bounding-box height only (biased by partial occlusion and floor contact) | code + bench | Floor-contact ranging on the measured floor plane with known width, near-side σ; overhead rim circle fit (known 0.60 m diameter) for alignment |
| L7 | Track management: one detection created a persistent track; a mis-ranged detection lived 30–60 s as a large obstacle; drift created duplicate tracks of the same drum | Gazebo run | Tentative tracks expire after 4 s unless confirmed (3 hits); observations with σxy > 1.5 m (conflicting range cues) neither start nor confirm tracks; association gate includes the vehicle's covariance growth since the track's last update |
| L8 | Acoustic association could assign posterior 1.0 to a mapped red drum while the pinger drum was not yet mapped | Gazebo run | Explicit "unmapped" hypothesis with the target-zone prior; selection requires p ≥ 0.8, margin ≥ 0.35, not ambiguous |
| L8b | Thin-flare colour: the box of a 1–3 px rod is mostly background; the dark-blue lane line and wall behind it voted "blue", so yellow and red rods became blue tracks (in a mission run the vehicle bumped the yellow flare as "blue") | Gazebo run + rendered probe | Colour evidence for flares from thin vertical structure only (neighbour-contrast test); uncoloured flare tracks are identified by the golf ball's rod colour before contact; a golf ball of another colour vetoes the bump |
| L9 | No separate ball perception; golf balls invisible to the planner | code | `task_perception`: payload ball (in claw / in drum / on floor), golf balls with rod colour, mat coverage, square markers, overhead drums |

## Planning and control

| # | v2.4 defect | Found by | v3.0 fix |
|---|---|---|---|
| P1 | Turn-then-go heading guidance and a lateral-speed clamp on an omnidirectional vehicle | code | Holonomic candidates (surge + sway + yaw together) |
| P2 | Footprint was a 0.37 m circle; the claw and a carried ball were not in the vertical extent | code | 0.60 × 0.40 m rectangle + 0.12 m margin; lowest point includes stage extension, open fingers, carried ball |
| P3 | Obstacle sonar ray-cast with zero beam width and no vertical extent: thin flare rods were missed between beams | code | 2° × 20° beam model with object z-extents |
| P4 | 2D sonar map marked low drums (seen by the wide vertical beam at range) as walls; A* refused a goal over a drum | Gazebo run | Echoes inside drums that lie below the vehicle are attributed to them; blocked goals route to the nearest free cell; a vehicle inside the inflated map can route out |
| P5 | Drum permission matched a single track id and judged the lowest point even when the claw was meant to be inside the drum; the planner then "escaped" sideways with the claw lowered | Gazebo run | Permission by drum centre (covers duplicate tracks) with the measured rim height; `tool_in_drum` judges the hull bottom; no escape motion and no odometry chasing while the claw is lowered (relative hold) |
| P6 | No emergency stop | code | `/mission/estop` latches zero thrust (controller) and holds the claw (manipulator) |
| P7 | `/clock` at the 1 kHz physics rate and joint states every step flooded the bridge | Gazebo run | `sauvc::WorldMonitor` publishes a 100 Hz clock; `sauvc::JointStateRate` 50 Hz |

## Repository hygiene

| # | v2.4 defect | v3.0 fix |
|---|---|---|
| R1 | README referenced `benchmark_motion.py`, `benchmark_landmark_recovery.py`, `benchmark_gate_traversal.py`, which were not in the archive | Scripts and docs now match; `scripts/benchmark_components.py` replaces them |
| R2 | `benchmark_autonomy.py` imported `planning.choose_velocity` (removed with the holonomic planner) | Retired with the other v2.4 benchmarks |
| R3 | Validation files described synthetic benchmarks only; no executed Gazebo result | docs/VALIDATION.md lists what was executed here and what was not |
| R4 | Rule notes based on an older rulebook | Rulebook 2027.2.1 research record (docs/RULES_COMPLIANCE.md) |

The original simulator is unchanged: compared with v2.4, the only modified file
under `src/simple_auv_simulation` is `urdf/auv_autonomy.urdf.xacro` (the ADVANCED
robot: claw, up camera, joint-state rate). The original robot URDF, launch files,
worlds, models, textures, lighting and `auv_manager` are byte-identical (`diff -rq`
against the v2.4 archive); in `object_detection` only `colour.py` changed (L8b: an
opt-in option enabled by the advanced stack; the original mode behaves as before).
