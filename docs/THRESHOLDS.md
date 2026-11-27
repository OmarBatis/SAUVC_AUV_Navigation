# Important thresholds: what they do, why this value, how to tune

All are ROS parameters (`src/auv_autonomy/config/autonomy.yaml`, node defaults) or
named constants at the top of `mission_fsm.py`; none is buried in a function.

## Motion and avoidance (`autonomy_planner`, `autonomy_controller`)

| Parameter | Value | Why / effect | Tune when |
|---|---|---|---|
| `max_speed` | 0.35 m/s | cruise; braking distance at 0.25 m/s² + 0.45 s latency ≈ 0.40 m | real braking measured; faster only with a faster detector |
| `precision_speed` | 0.12 m/s | alignment, retreat, stroke start | — |
| `braking_acceleration` / `forward_acceleration` | 0.25 / 0.20 m/s² | the controller ramps with these and the planner's rollouts use the same model | identify on the vehicle (THRUSTERS.md) |
| `sensor_latency` | 0.45 s | minimum latency budget per rollout (camera + inference + planning); grows automatically when the primary camera's inference is late | measure `/perception/heartbeat` on the Jetson |
| `clearance_margin` | 0.12 m | added to the 0.60 × 0.40 m hull rectangle | hull size |
| `avoidance_min_range` | 1.5 m | earliest reactive trigger for a flare on the path (centre to axis); speed and uncertainty raise it | — |
| `max_localization_std` | 0.6 m | above it: slow to `uncertain_speed` (0.20) and inflate wall priors — **no stop** (a stop on uncertainty froze v2.4) | — |
| `require_obstacle_sonar` | true (reference) / false (low-cost) | with a sonar, a stale scan stops motion; without one, obstacles come from cameras + priors | match the hardware |
| `golf_ball_min_depth`, ball height 0.6–1.0 m above the floor | 0.35 m | golf-ball obstacles must sit where an 80 cm flare top can be | flare height |
| controller `command_timeout` | 0.4 s | zero output on a silent planner | — |
| track age limit | 30 s | stale tracks are dropped (also the gate and the orange flare: keeping them with an age-inflated radius trapped the vehicle or closed the gate in missions int22/int23; `persistent_labels` is off) | odometry drift rate on the vehicle |

**Why the vehicle no longer crawls or stops at the gate** (prompt §7): gate posts are
obstacles with their own *relative* track covariance (not the absolute odometry
σ, which closed the 1.5 m opening in v2.4); the post uncertainty is shown not to
close the clear width (`test_gate_range_uncertainty_does_not_close_the_clear_width`);
`CROSS_GATE` drives straight through at up to 0.28 m/s; and from v3.1 a gate mapped
from ≥ 4 PnP measurements is crossed after 6 s at the standoff even when the detector stops
reporting it at 1.6 m (`GATE_BLIND_WAIT`, `GATE_BLIND_HITS`).

## Mission FSM (`mission_fsm.py`)

| Constant | Value | Meaning |
|---|---|---|
| `SPECS[state]` | e.g. SEARCH_GATE 180 s, ALIGN_GATE 70 s, CROSS_GATE 45 s, FLARE_SEARCH 240 s (160 s in v3.0: mission run int20 covered only 4 of the 8 viewpoints at the slowed, uncertain-localization speed and missed the red flare) | timeout + failure transition of every state |
| `MAX_RETRIES` | e.g. ALIGN_GATE 3, DEPLOY_BALL 3, GRASP 3, FLARE_BUMP 2 | bounded retries |
| `GATE_SCAN_YAW`, `GATE_SCAN_PERIOD` | 0.6 rad, 16 s | heading sweep while searching the gate line |
| `arena_gate_normal_tolerance_deg` | 15° | gate normal must be within this of the pool axis, else the axis is used |
| `GOLF_BEFORE_BUMP_FRAMES`, `..._WAIT` | 2 frames, 8 s | no flare contact without seeing its golf ball |
| `arena_task_flares_beyond_gate` | true | flare-coloured tracks short of the gate plane are never targets (orange flare) |
| `GOLF_VIEW_RANGE`, `GOLF_VIEW_TIME` | 0.6–2.5 m, 2 s | when absence of the ball counts as "dropped" |
| `GOLF_BEARING_LATERAL`, `GOLF_BEARING_HEIGHT` | 0.25 m, 0.15 m | a ball whose camera ray passes this close to the rod axis, at the top's height, is "still on the rod" at ANY range (size-based ranges of a few-pixel ball are ±30 %) |
| `GOLF_RELOCATE_FRAMES` | 4 | sightings after a stroke ⇒ re-locate the flare (mapped rod, else median) and bump again (bounded by `MAX_RETRIES['FLARE_BUMP']`) |
| `FLARE_VETO_SIGHTINGS` | 3 distinct sightings, > 2× the target colour | golf balls on a rod of ANOTHER colour at the target before the target is rejected as misread (one misread sighting vetoed the correct red flare in int21) |
| `FLARE_REACH` | 0.15 m | "dislodged" may be claimed only if the hull front came this close to the rod axis or was stopped by the rod |
| `mission_budget` | 840 s | forced surfacing time; a reserve to reach the square is kept |
| drum selection | p ≥ 0.8, margin ≥ 0.35 | acoustic/visual association before committing to a drum |
| `GRASP_PALM_ABOVE_FLOOR` | 0.075 m | palm above the drum's inner floor at the grasp (closed tips 1.4 cm above the floor, below the ball equator); the extension follows the current depth while lowering |
| `GRASP_CLOSE_MAX`, `GRASP_RAISE_STEP` | 4 s, 5 mm (≤ 2 steps) | the cage is judged when the claw stops moving (at most 4 s after the close command); a blocked closure raises the palm for the next attempt |
| `arena_altitude_measures_drum_floor` | true (sonar) / false (floor prior) | whether the altitude is a measurement inside the drum or the pool floor from the survey |
| `CLAW_JAM_TIME`, `SPECS['RECOVER_CLAW']` | 3 s, 45 s | stage extended (> 3 cm) and not moving 5 mm for 3 s while being stowed = jammed: rise until the claw clears the drum rim, back off the drum, continue; 45 s covers rising + backing off |
| `DRUM_FOOTPRINT_RADIUS` | 0.288 m | drum radius in planner permissions; backing off ends at this + the hull's circumscribed radius + 0.15 m from the drum centre |
| `SURFACE_REACH_TIME` | 30 s | a surfacing point (clear of the square frame) not reached in this time is given up and the vehicle ascends where it is (int25 never surfaced: its point lay behind an inflated wall prior) |

Simulated claw stage (`urdf/auv_autonomy.urdf.xacro`, simulation only): commanded travel 0–0.40 m at
≤ 0.15 m/s (controller `cmd_max`), joint speed limit 0.25 m/s, end stops −0.02 / 0.42 m. Keep the
joint limits outside the commanded range: in Gazebo/DART a joint driven at exactly its speed limit
coasts into the end stop, and a joint that hits an end stop at speed stays locked (mission run int24).

## Perception and mapping

| Parameter | Value | Meaning |
|---|---|---|
| `conf_threshold` | 0.30 | detector score; the tracker and FSM add evidence on top |
| `colour_method` (detector, task perception) | `water_contrast` | colour after YOLO from the object's contrast with the water beside it (linear RGB ratios, fitted Gaussian classes in `object_detection/config/colour_model.json`); `hue_ranges` = the v3.1 hue votes |
| colour model `min_posterior`, `min_snr`, `min_flare_height_fraction` | 0.95, 2.0, 0.12 | below any of them the colour is `unknown` with a reason (ambiguous, weak contrast, flare box < 12 % of the image height); unknown is a valid answer, the vehicle decides when closer |
| colour `minimum_saturation`, `minimum_value`, hue ranges (`hue_ranges` only) | 55, 25, see colour.json | OpenCV hue votes; unknown is a valid answer |
| `white_balance` (detector, localizer) | `gray_world`, gains 0.6–3.0 | colour constancy for `hue_ranges` colours and the gate-post keypoints; `water_contrast` reads the raw frame |
| `stable_frames` | 2 | colour must repeat before a label is used |
| `orange_flare_min_height` / `task_flare_max_height` | 1.17 m / 1.10 m | size gate between the 1.5 m orange flare and 0.84 m task flares |
| tracker `confirm_hits`, `tentative_age`, `informative_sigma` | 3, 4 s, 1.5 m | tracks need 3 consistent observations; very uncertain ranges are not used to update |

## Localization

| Parameter | Value | Meaning |
|---|---|---|
| `vo_scale_error`, `vo_heading_error` | 1.5 %, 0.01 rad per m | systematic error growth in the reported covariance |
| `vo_max_coast` | 0.5 s | coasting before "lost" |
| `floor_heading_gate_deg` | 6° | floor-line residuals beyond this are rejected |
| `floor_heading_drift_deg_sqrt_s` | 0.1 °/√s | heading-correction process noise (AHRS drift) |
| `floor_heading_max_mat_fraction` | 5 % | no heading update over the mat (its edges are not pool-aligned) |

## Hardware layer (`auv_hardware`, firmware)

| Parameter | Value | Meaning |
|---|---|---|
| thruster_manager `command_timeout` | 0.3 s | neutral on a silent controller |
| `slew_rate_n_per_s` | 80 N/s | smooth thrust changes |
| hub `link_timeout_ms` | 250 ms | FAILSAFE neutral on a silent computer |
| hub slew | 2 µs/ms | neutral → full in 0.2 s |
| hub low battery | 13.6 V (4S) | flag in the status |
| acoustic onset | 12 dB over noise, 6 dB over guards, 2 blocks | ping detection on the MCU |

## Simulator (not vehicle parameters)

Water / light / camera ranges per profile: docs/SIMULATOR.md. AHRS drift: ±0.35°/min
nominal, ±1.5°/min stress.
